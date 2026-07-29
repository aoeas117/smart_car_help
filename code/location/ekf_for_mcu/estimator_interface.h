/**********************************************************************************************************************
 * \file estimator_interface.h
 * \brief PX4 EKF2 core -- state indices, sensor types, filter parameters
 *
 * State convention:
 *   Nominal state (16-D): quaternion(4) + velocity(3) + position(3) + gb(3) + ab(3)
 *   Error state  (15-D): dth(3) + dv(3) + dp(3) + dgb(3) + dab(3)
 *
 * \copyright BSD 3-Clause
 *********************************************************************************************************************/

#ifndef EKF2_ESTIMATOR_INTERFACE_H_
#define EKF2_ESTIMATOR_INTERFACE_H_

#include <stdint.h>
#include <math.h>

namespace ekf2
{

/* =========================================================================
 * 1.  Time base & data quality
 * ========================================================================= */

typedef uint32_t us_t;

enum class Quality : uint8_t {
    FAULT = 0, STALE = 1, VALID = 2, EXCELLENT = 3
};

/* =========================================================================
 * 2.  Earth constants (WGS84)
 * ========================================================================= */

static constexpr float GRAVITY_MSS    = 9.80665f;
static constexpr float WGS84_A        = 6378137.0f;
static constexpr float WGS84_F        = 1.0f / 298.257223563f;
static constexpr float WGS84_E2       = 2.0f * WGS84_F - WGS84_F * WGS84_F;
static constexpr float EARTH_ROT_RATE = 7.2921159e-5f;

inline float latRadToMeridianRadius(float lat_rad) {
    float s = sinf(lat_rad);
    return WGS84_A * (1.0f - WGS84_E2) / powf(1.0f - WGS84_E2 * s * s, 1.5f);
}
inline float latRadToTransverseRadius(float lat_rad) {
    float s = sinf(lat_rad);
    return WGS84_A / sqrtf(1.0f - WGS84_E2 * s * s);
}

/* =========================================================================
 * 3.  Nominal state indices (16-D)
 * ========================================================================= */

struct State {
    static constexpr uint8_t QW=0, QX=1, QY=2, QZ=3;
    static constexpr uint8_t VN=4, VE=5, VD=6;
    static constexpr uint8_t PN=7, PE=8, PD=9;
    static constexpr uint8_t GBX=10, GBY=11, GBZ=12;
    static constexpr uint8_t ABX=13, ABY=14, ABZ=15;
    static constexpr uint8_t SIZE = 16;
};

/* =========================================================================
 * 4.  Error-state indices (15-D)
 * ========================================================================= */

struct ErrState {
    static constexpr uint8_t DTHX=0, DTHY=1, DTHZ=2;
    static constexpr uint8_t DVN=3, DVE=4, DVD=5;
    static constexpr uint8_t DPN=6, DPE=7, DPD=8;
    static constexpr uint8_t DGBX=9, DGBY=10, DGBZ=11;
    static constexpr uint8_t DABX=12, DABY=13, DABZ=14;
    static constexpr uint8_t ERR_SIZE = 15;
};

static constexpr uint8_t N_ERR = 15;
static_assert(N_ERR == ErrState::ERR_SIZE, "N_ERR must equal ERR_SIZE");

/* =========================================================================
 * 5.  Filter timing constants
 * ========================================================================= */

static constexpr float IMU_DT_MIN_SEC = 0.001f;
static constexpr float IMU_DT_MAX_SEC = 0.100f;

/* IMU 输出数据率 —— 本工程唯一真源。
 *
 *  这个值必须和三处保持一致, 改动时一起改:
 *    1. ins_middleware.c 里 icm42688_config_t.odr  (硬件 ODR 寄存器)
 *    2. cpu0_main.c 里 pit_ms_init(CCU60_CH1, N)   (节拍周期 = 1000/ODR ms)
 *    3. control_kconfig.h 的 CONTROL_ISR_RATE_HZ   (仅文档用)
 *
 *  为什么要有这个常量: 静止对准的样本数门限 min_count = still_time_s × ODR
 *  原来在 ekf.h 和 ins_c_api.cpp 里各硬编码了一次 "× 1000.0f"。降 ODR 时
 *  若漏改, 5 秒静止在 500Hz 下只有 2500 个样本, 而门限仍是 5000 ——
 *  bias_capture.ready() 永远为假, 对准卡死直到超时。 */
static constexpr float IMU_ODR_HZ = 500.0f;

/* =========================================================================
 * 6.  Sensor data types
 * ========================================================================= */

struct ImuData {
    float delta_angle[3];
    float delta_velocity[3];
    float dt_angle;
    float dt_velocity;
};
struct ImuSample { us_t timestamp; ImuData data; Quality quality; };

struct MagData { float field_ga[3]; };
struct MagSample { us_t timestamp; MagData data; Quality quality; };

struct GpsData {
    double lat, lon; float alt_msl; float vel_ned[3];
    float hacc, vacc, sacc; uint8_t fix_type, num_sats; float pdop;
};
struct GpsSample { us_t timestamp; GpsData data; Quality quality; };

struct WheelOdomData { float speed_ms; };
struct WheelOdomSample { us_t timestamp; WheelOdomData data; Quality quality; };

/* =========================================================================
 * 7.  Filter parameters
 * ========================================================================= */

struct ImuNoiseParams {
    float gyro_noise, accel_noise, gyro_bias_p_noise, accel_bias_p_noise;
};
struct SensorNoiseParams {
    float mag_xy, mag_z, gps_pos_xy, gps_pos_z, gps_vel, gps_yaw, wheel_odom;
};
struct AlignNoiseParams {
    float tilt, heading, vel, pos;
};
struct EkfParams {
    ImuNoiseParams imu; SensorNoiseParams sensor;
    AlignNoiseParams align;
    float mag_declination_rad, mag_inclination_rad, mag_strength_ut;
    uint32_t fusion_mask;
    double origin_lat, origin_lon; float origin_alt;
    /* 对准参数: 修改时自动联动 Ekf::reset / ins_apply_params 同步 */
    float still_threshold_rad;   /* [rad/s] 静止判定阈值, → ctrl.mode_ctrl */
    float still_time_s;           /* [s] 静止时长, → still_duration_s + min_count(×IMU_ODR_HZ) */
    float min_vel_for_heading;
};

enum FusionMask : uint32_t {
    FUSE_GPS_POS = 1u<<0, FUSE_GPS_VEL = 1u<<1, FUSE_MAG = 1u<<2, FUSE_WHEEL_ODOM = 1u<<3,
    FUSE_GPS_YAW = 1u<<4,
};

/* =========================================================================
 *  ICM-42688-P tuned defaults (all paths use these as baseline).
 *
 *  Derived from datasheet (200 Hz LPF, ENBW≈314 Hz; σ 只取决于 LPF, 与 ODR 无关):
 *    Gyro  ARW 2.8 mdps/√Hz  → σ_gyro  ≈ 8.7e-4 rad/s  → ×1.7 → 1.5e-3
 *    Accel VRW 70 µg/√Hz     → σ_accel ≈ 1.2e-2 m/s²  → ×3.0 → 3.5e-2
 *    Gyro  bias instability ~2 °/h → σ_gb ≈ 1.0e-5     → ×3.0 → 3.0e-5
 * ========================================================================= */

inline EkfParams defaultEkfParams() {
    EkfParams p{};
    /* IMU noise -- ICM-42688-P datasheet derived */
    p.imu.gyro_noise=0.0015f; p.imu.accel_noise=0.035f;
    p.imu.gyro_bias_p_noise=0.001f; p.imu.accel_bias_p_noise=0.0003f;
    /* sensor noise -- conservative baselines */
    p.sensor.mag_xy=3.0f; p.sensor.mag_z=4.0f;
    p.sensor.gps_pos_xy=2.0f; p.sensor.gps_pos_z=5.0f; p.sensor.gps_vel=0.5f; p.sensor.gps_yaw=0.1f; p.sensor.wheel_odom=0.05f;
    p.align.tilt=0.25f; p.align.heading=3.1416f; p.align.vel=1.0f; p.align.pos=10.0f;
    p.mag_declination_rad=0; p.mag_inclination_rad=1.0f; p.mag_strength_ut=50.0f;
    p.fusion_mask=0x07;
    p.still_threshold_rad=0.05f; p.still_time_s=5.0f;
    p.min_vel_for_heading=2.0f;
    return p;
}

/* Tighter ICM-42688-P variant:  same noise baseline as default, but narrower
 * GPS noise + alignment for known-good u-blox GNSS receivers. */
inline EkfParams icm42688pEkfParams() {
    EkfParams p = defaultEkfParams();
    p.sensor.gps_pos_xy=1.5f; p.sensor.gps_pos_z=3.0f; p.sensor.gps_vel=0.3f; p.sensor.gps_yaw=0.08f;
    p.align.tilt=0.1f; p.align.vel=0.5f;
    p.still_threshold_rad=0.03f;
    return p;
}

/* =========================================================================
 * 8.  Filter mode
 * ========================================================================= */

enum FilterMode : uint8_t {
    MODE_INIT=0, MODE_TILT_ALIGN=1, MODE_NAVIGATION=2, MODE_FAULT=3
};

/* =========================================================================
 * 9.  Stillness detector
 * ========================================================================= */

struct StillnessDetector {
    float still_timer, required_time, gyro_threshold, accel_threshold;
    StillnessDetector()
        : still_timer(0.0f), required_time(0.3f), gyro_threshold(0.03f), accel_threshold(0.3f) {}
    int update(float gyro_norm, float accel_norm, float dt) {
        bool still_now = (gyro_norm < gyro_threshold)
                      && (fabsf(accel_norm - GRAVITY_MSS) < accel_threshold);
        if (still_now) { still_timer += dt; if (still_timer >= required_time) { still_timer = required_time; return 2; } return 1; }
        else { still_timer = 0.0f; return 0; }
    }
    void reset() { still_timer = 0.0f; }
};

/* =========================================================================
 * 10. IMU bias capture
 *
 *  同步约束 (单源派生, Ekf::reset + ins_apply_params 共同维护):
 *    min_count = still_time_s × IMU_ODR_HZ   (见本文件第 5 节的 IMU_ODR_HZ)
 *    ctrl.mode_ctrl.still_duration_s = still_time_s
 *    ctrl.mode_ctrl.still_threshold_rad = still_threshold_rad
 *
 *  修改 still_time_s → 自动联动 min_count + still_duration_s.
 *  修改 IMU_ODR_HZ  → 自动联动 min_count.
 * ========================================================================= */

struct ImuBiasCapture {
    float sum_gyro[3], sum_accel[3]; uint16_t count, min_count;
    /* 默认值仅为构造期占位, reset() 中会被 still_time_s × IMU_ODR_HZ 覆盖 */
    ImuBiasCapture() : count(0), min_count((uint16_t)(5.0f * IMU_ODR_HZ))
    { sum_gyro[0]=sum_gyro[1]=sum_gyro[2]=0; sum_accel[0]=sum_accel[1]=sum_accel[2]=0; }
    bool addSample(const float g[3], const float a[3]) {
        sum_gyro[0]+=g[0]; sum_gyro[1]+=g[1]; sum_gyro[2]+=g[2];
        sum_accel[0]+=a[0]; sum_accel[1]+=a[1]; sum_accel[2]+=a[2];
        count++; return count >= min_count;
    }
    void getGyroBias(float b[3]) const { float inv=1.0f/count; b[0]=sum_gyro[0]*inv; b[1]=sum_gyro[1]*inv; b[2]=sum_gyro[2]*inv; }
    void getGravityDir(float g[3]) const { float inv=1.0f/count; g[0]=sum_accel[0]*inv; g[1]=sum_accel[1]*inv; g[2]=sum_accel[2]*inv; }
    float getLocalGravity() const { float inv=1.0f/count; float ax=sum_accel[0]*inv,ay=sum_accel[1]*inv,az=sum_accel[2]*inv; return sqrtf(ax*ax+ay*ay+az*az+1e-10f); }
    void getAccelBias(float ab[3], float lg) const {
        float inv=1.0f/count; float ax=sum_accel[0]*inv,ay=sum_accel[1]*inv,az=sum_accel[2]*inv;
        float n=sqrtf(ax*ax+ay*ay+az*az+1e-10f), s=lg/n;
        ab[0]=ax-ax*s; ab[1]=ay-ay*s; ab[2]=az-az*s;
    }
    bool ready() const { return count >= min_count; }
    void reset() { sum_gyro[0]=sum_gyro[1]=sum_gyro[2]=0; sum_accel[0]=sum_accel[1]=sum_accel[2]=0; count=0; }
};

/* =========================================================================
 * 11. Accel noise estimator (dynamic R matrix)
 * ========================================================================= */

struct AccelNoiseEstimator {
    float var_ema, alpha, noise_floor, max_var;
    AccelNoiseEstimator() : var_ema(0.0001f), alpha(0.01f), noise_floor(0.0001f), max_var(0.25f) {}
    void update(const float a[3], float) {
        float n=sqrtf(a[0]*a[0]+a[1]*a[1]+a[2]*a[2]);
        float dev=n-GRAVITY_MSS, var=dev*dev;
        float rate=(var>var_ema)?(alpha*5.0f):alpha;
        var_ema+=rate*(var-var_ema);
        if (var_ema<noise_floor) var_ema=noise_floor;
        if (var_ema>max_var) var_ema=max_var;
    }
    float getSigma() const { return sqrtf(var_ema); }
    void reset() { var_ema=noise_floor; }
};

/* =========================================================================
 * 12. GPS noise estimator -- innovation-based dynamic R (PX4 pattern)
 *
 *  Uses the EMA variance of GPS position/velocity innovations to learn
 *  the real-world measurement noise.  This catches multipath, poor geometry,
 *  and other error sources that the receiver's own accuracy estimate may miss.
 *
 *  Fast-rise / slow-decay:  alpha_x5 when innovation variance exceeds EMA
 *  (catch sudden degradation), alpha when below (gradual recovery).
 * ========================================================================= */

struct GpsNoiseEstimator {
    float var_pos_h_ema;     // EMA variance for horizontal position [m²]  (N/E axes)
    float var_pos_v_ema;     // EMA variance for vertical position   [m²]  (D axis)
    float var_vel_ema;       // EMA variance for velocity            [m²/s²]
    float alpha;             // smoothing coefficient (0.005 ~ 0.02)
    float var_pos_h_floor;   // floor from params.sensor.gps_pos_xy  [m²]
    float var_pos_v_floor;   // floor from params.sensor.gps_pos_z   [m²]
    float var_vel_floor;     // floor from params.sensor.gps_vel     [m²/s²]
    float var_pos_h_max;     // cap [m²]
    float var_pos_v_max;     // cap [m²]
    float var_vel_max;       // cap [m²/s²]

    GpsNoiseEstimator()
        : var_pos_h_ema(4.0f), var_pos_v_ema(16.0f), var_vel_ema(0.25f), alpha(0.01f)
        , var_pos_h_floor(0.25f), var_pos_v_floor(1.0f), var_vel_floor(0.01f)
        , var_pos_h_max(100.0f), var_pos_v_max(400.0f), var_vel_max(25.0f)
    {}

    /** Configure floors and caps from EKF noise baselines.
     *  Must be called after ins_init() / ins_update_params() so the
     *  estimator reflects the user-configured noise parameters. */
    void configure(float base_pos_xy, float base_pos_z, float base_vel) {
        var_pos_h_floor = base_pos_xy * base_pos_xy;
        var_pos_v_floor = base_pos_z  * base_pos_z;
        var_vel_floor   = base_vel    * base_vel;
        /* caps: 20× baseline sigma² (sigma ≈ 4.5× baseline) */
        var_pos_h_max   = var_pos_h_floor * 20.0f;
        var_pos_v_max   = var_pos_v_floor * 20.0f;
        var_vel_max     = var_vel_floor   * 20.0f;
        /* hard ceiling for safety */
        if (var_pos_h_max > 400.0f) var_pos_h_max = 400.0f;
        if (var_pos_v_max > 400.0f) var_pos_v_max = 400.0f;
        if (var_vel_max   > 25.0f)  var_vel_max   = 25.0f;
    }

    /** Per-axis EMA update (shared implementation). */
    void updateAxis(float innov, float& var_ema, float floor, float max_v) {
        float var = innov * innov;
        float rate = (var > var_ema) ? (alpha * 5.0f) : alpha;   // fast rise, slow decay
        var_ema += rate * (var - var_ema);
        if (var_ema < floor) var_ema = floor;
        if (var_ema > max_v) var_ema = max_v;
    }

    /** Feed horizontal position innovation (N/E RMS). */
    void updatePosH(float innov_h) {
        updateAxis(innov_h, var_pos_h_ema, var_pos_h_floor, var_pos_h_max);
    }

    /** Feed vertical position innovation (D axis). */
    void updatePosV(float innov_v) {
        updateAxis(innov_v, var_pos_v_ema, var_pos_v_floor, var_pos_v_max);
    }

    /** Feed 3-D velocity innovation (NED RMS). */
    void updateVel(const float y[3]) {
        float var = (y[0]*y[0] + y[1]*y[1] + y[2]*y[2]) / 3.0f;
        float rate = (var > var_vel_ema) ? (alpha * 5.0f) : alpha;
        var_vel_ema += rate * (var - var_vel_ema);
        if (var_vel_ema < var_vel_floor) var_vel_ema = var_vel_floor;
        if (var_vel_ema > var_vel_max)   var_vel_ema = var_vel_max;
    }

    float getPosHSigma() const { return sqrtf(var_pos_h_ema); }
    float getPosVSigma() const { return sqrtf(var_pos_v_ema); }
    float getVelSigma()  const { return sqrtf(var_vel_ema); }

    void reset() {
        var_pos_h_ema = var_pos_h_floor;
        var_pos_v_ema = var_pos_v_floor;
        var_vel_ema   = var_vel_floor;
    }
};

/* =========================================================================
 * 13. IMU mounting calibration
 * ========================================================================= */

struct ImuMounting {
    float q[4]; bool calibrated;
    ImuMounting() { reset(); }
    void setFromGravity(const float g[3]) {
        float gx=g[0],gy=g[1],gz=g[2],gn=sqrtf(gx*gx+gy*gy+gz*gz+1e-10f);
        gx/=gn; gy/=gn; gz/=gn;
        float roll=atan2f(gy,gz), pitch=-asinf(gx);
        float cr=cosf(roll*.5f),sr=sinf(roll*.5f),cp=cosf(pitch*.5f),sp=sinf(pitch*.5f);
        q[0]=cr*cp; q[1]=sr*cp; q[2]=cr*sp; q[3]=-sr*sp; calibrated=true;
    }
    void rotate(const float vi[3], float vo[3]) const {
        float qw=q[0],qx=q[1],qy=q[2],qz=q[3];
        float t0=-qx*vi[0]-qy*vi[1]-qz*vi[2];
        float t1= qw*vi[0]+qy*vi[2]-qz*vi[1];
        float t2= qw*vi[1]+qz*vi[0]-qx*vi[2];
        float t3= qw*vi[2]+qx*vi[1]-qy*vi[0];
        vo[0]=t0*(-qx)+t1*qw+t2*(-qz)-t3*(-qy);
        vo[1]=t0*(-qy)+t2*qw+t3*(-qx)-t1*(-qz);
        vo[2]=t0*(-qz)+t3*qw+t1*(-qy)-t2*(-qx);
    }
    void reset() { q[0]=1.0f; q[1]=q[2]=q[3]=0.0f; calibrated=false; }
};

/* =========================================================================
 * 14. Navigation output
 * ========================================================================= */

struct NavOutput {
    us_t timestamp; float quat[4], euler[3];
    float vn,ve,vd, pn,pe,pd;
    float gyro_bias[3], accel_bias[3];
    float tilt_accuracy, heading_accuracy, vel_accuracy, pos_accuracy;
    uint8_t filter_mode, gps_fix_type, sensor_health;
};

} // namespace ekf2
#endif /* EKF2_ESTIMATOR_INTERFACE_H_ */
