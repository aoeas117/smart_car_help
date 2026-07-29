# INS 模块 API 参考手册

> 已实现模块：`ins_types.hpp` . `ins_calib.hpp` . `ins_control.hpp`

---

## 目录

- [ins_types.hpp -- 类型与常量](#1-instypeshpp)
- [ins_calib.hpp -- 在线标定](#2-inscalibhpp)
- [ins_control.hpp -- 滤波健康监控](#3-inscontrolhpp)
- [快速集成示例](#4-快速集成示例)

---

## 1. ins_types.hpp

### 1.1 命名空间

所有类型在 `namespace ins` 中。

### 1.2 基础类型

| 类型 | 定义 | 说明 |
|------|------|------|
| `us_t` | `uint32_t` | 微秒时间戳，~71分钟回绕（滤波器用差值安全处理） |
| `Quality` | `enum : uint8_t` | `FAULT=0, STALE=1, VALID=2, EXCELLENT=3` |

### 1.3 物理常量

```cpp
GRAVITY_MSS    = 9.80665f         // 标准重力加速度 [m/s^2]
WGS84_A        = 6378137.0f       // 椭球半长轴 [m]
WGS84_F        = 1/298.257223563  // 扁率
WGS84_E2       = 2f - f^2         // 第一偏心率^2
EARTH_ROT_RATE = 7.2921159e-5f   // 地球自转角速率 [rad/s]
```

**WGS84 辅助函数**:

```cpp
float latRadToMeridianRadius(float lat_rad);     // 子午圈曲率半径 [m]
float latRadToTransverseRadius(float lat_rad);   // 卯酉圈曲率半径 [m]
```

### 1.4 状态向量索引

#### `Core16` -- 16态核心（默认）

| 枚举 | 值 | 物理量 | 单位 |
|------|----|--------|------|
| `QW, QX, QY, QZ` | 0-3 | 姿态四元数 (Hamilton: w,x,y,z) | -- |
| `VN, VE, VD` | 4-6 | NED 速度 | m/s |
| `PN, PE, PD` | 7-9 | NED 位置（相对原点） | m |
| `GBX, GBY, GBZ` | 10-12 | 陀螺零偏（角增量偏差） | rad/s |
| `ABX, ABY, ABZ` | 13-15 | 加计零偏（速增量偏差） | m/s^2 |
| `CORE_SIZE` | 16 | -- | -- |

#### `MagExt` -- 磁力计扩展（+6态，索引 16-21）

| 枚举 | 值 | 物理量 | 单位 |
|------|----|--------|------|
| `MAG_IX, MAG_IY, MAG_IZ` | 16-18 | 地磁 NED 场矢量 | μT |
| `MAG_BX, MAG_BY, MAG_BZ` | 19-21 | 机体磁场（硬铁偏置） | μT |

#### `WindExt` -- 风速扩展（+2态，索引 22-23）

| 枚举 | 值 | 物理量 | 单位 |
|------|----|--------|------|
| `WIND_NE, WIND_JE` | 22-23 | 东北风速 | m/s |
| `FULL_SIZE` | 24 | 完整状态维度 | -- |

### 1.5 传感器消息类型

所有传感器消息遵循统一模式：**时间戳 + 数据 + 质量标记**。

#### `ImuSample` -- IMU 数据

```cpp
struct ImuData {
    float delta_angle[3];      // 角度增量 [rad]   (机体坐标系)
    float delta_velocity[3];   // 速度增量 [m/s]   (机体坐标系)
    float dt_angle;            // 角度积分时间 [s]
    float dt_velocity;         // 速度积分时间 [s]
};
struct ImuSample { us_t timestamp; ImuData data; Quality quality; };
```

> **重要**：使用**增量**而非瞬时速率 -- 支持上游的圆锥/划桨补偿。

#### `MagSample` -- 磁力计

```cpp
struct MagData { float field_ga[3]; };   // 机体磁场 [μT]
struct MagSample { us_t timestamp; MagData data; Quality quality; };
```

#### `BaroSample` -- 气压计

```cpp
struct BaroData {
    float pressure_pa;         // 绝对气压 [Pa]
    float temperature_c;       // 温度 [degC]
};
struct BaroSample { us_t timestamp; BaroData data; Quality quality; };
```

#### `GpsSample` -- GNSS

```cpp
struct GpsData {
    double lat, lon;           // 经纬度 [deg]
    float  alt_msl;            // 海拔 (MSL) [m]
    float  vel_ned[3];         // NED 速度 [m/s]
    float  hacc;               // 水平精度 (1sig) [m]
    float  vacc;               // 垂直精度 (1sig) [m]
    float  sacc;               // 速度精度 (1sig) [m/s]
    uint8_t fix_type;          // 0=none 2=2D 3=3D 4=RTK-float 5=RTK-fixed
    uint8_t num_sats;          // 卫星数
    float  pdop;               // 位置 DOP
};
```

#### `HeadingSample` -- 外部航向

```cpp
struct HeadingData { float heading_rad; float accuracy_rad; };
```

#### `FlowSample` -- 光流

```cpp
struct FlowData {
    float flow_xy[2];          // 像素流速 [rad/s]
    float gyro_xy[2];          // 同步陀螺速率 [rad/s]
    float range_m;             // 对地距离 [m]
    float dt;                  // 积分时间 [s]
};
```

### 1.6 EKF 参数配置

#### `ImuNoiseParams` -- IMU 噪声模型

| 字段 | 单位 | 说明 |
|------|------|------|
| `gyro_noise` | rad/s | 角速率白噪声 (VRW) |
| `accel_noise` | m/s^2 | 加速度白噪声 (ARW) |
| `gyro_bias_p_noise` | rad/s/sqrts | 陀螺零偏随机游走 |
| `accel_bias_p_noise` | m/s^2/sqrts | 加计零偏随机游走 |

#### `SensorNoiseParams` -- 量测噪声

| 字段 | 单位 | 说明 |
|------|------|------|
| `mag_xy` / `mag_z` | μT | 磁力计噪声 |
| `baro` | m | 气压计高度噪声 |
| `gps_pos_xy` / `gps_pos_z` | m | GPS 位置噪声 |
| `gps_vel` | m/s | GPS 速度噪声 |
| `heading` | rad | 外部航向噪声 |

#### `AlignNoiseParams` -- 初始对准不确定性

| 字段 | 单位 | 说明 |
|------|------|------|
| `tilt` | rad | 倾斜角初始不确定性 |
| `heading` | rad | 航向初始不确定性 |
| `vel` | m/s | 速度初始不确定性 |
| `pos` | m | 位置初始不确定性 |

#### `GateParams` -- 创新门控

| 字段 | 默认值 | 说明 |
|------|--------|------|
| `primary` | 5.0 | 3D 量测门控 (~=99.9% chi^2) |
| `baro` | 4.0 | 1D 气压计门控 |
| `heading` | 4.0 | 1D 航向门控 |
| `max_consecutive_fails` | 5 | 连续超限后拒绝 |

#### `EkfParams` -- 主参数集

```cpp
struct EkfParams {
    ImuNoiseParams    imu;
    SensorNoiseParams sensor;
    AlignNoiseParams  align;
    GateParams        gates;

    float mag_declination_rad;   // 磁偏角 [rad]
    float mag_inclination_rad;   // 磁倾角 [rad]
    float mag_strength_ut;       // 总磁场强度 [μT]
    float gps_delay_ms;          // GPS 延迟 [ms]

    uint32_t fusion_mask;        // 位掩码: GPS_POS=1, GPS_VEL=2, MAG=4, BARO=8, ...
    float origin_lat, origin_lon, origin_alt;  // NED 原点

    float still_threshold_rad;   // 静止检测阈值 [rad/s]
    float still_time_s;          // 对准所需静止时间
    float min_vel_for_heading;   // GPS 航向初始化最小速度

    float max_covariance_diag;   // 协方差对角线重置阈值
    float max_innovation;        // 创新硬限幅
};
```

#### `FusionMask` -- 融合使能位

```cpp
enum FusionMask : uint32_t {
    FUSE_GPS_POS  = 1u << 0,    // GPS 位置
    FUSE_GPS_VEL  = 1u << 1,    // GPS 速度
    FUSE_MAG      = 1u << 2,    // 磁力计
    FUSE_BARO     = 1u << 3,    // 气压计
    FUSE_HEADING  = 1u << 4,    // 外部航向
    FUSE_FLOW     = 1u << 5,    // 光流
    FUSE_GPS_YAW  = 1u << 6,    // 双天线 GPS 航向
};
```

#### 默认参数工厂

```cpp
EkfParams defaultEkfParams();   // ICM-20602 级别 MEMS，保守默认值
```

### 1.7 输出结构 `NavOutput`

```cpp
struct NavOutput {
    us_t    timestamp;
    float   quat[4];              // 姿态 (w,x,y,z)
    float   euler[3];             // 姿态 (roll,pitch,yaw) [rad]
    float   vn, ve, vd;           // NED 速度 [m/s]
    float   pn, pe, pd;           // NED 位置 [m]
    float   gyro_bias[3];         // 陀螺零偏 [rad/s]
    float   accel_bias[3];        // 加计零偏 [m/s^2]
    float   tilt_accuracy;        // 倾斜精度 [rad]
    float   heading_accuracy;     // 航向精度 [rad]
    float   vel_accuracy;         // 速度精度 [m/s]
    float   pos_accuracy;         // 位置精度 [m]
    uint8_t filter_mode;          // FilterMode 枚举
    uint8_t gps_fix_type;         // 最后一次 GPS 定位类型
    uint8_t sensor_health;        // 健康传感器位掩码
};
```

### 1.8 滤波器模式

```cpp
enum FilterMode : uint8_t {
    MODE_INIT          = 0,   // 初始化
    MODE_TILT_ALIGN    = 1,   // 加计取水平姿态
    MODE_HEADING_ALIGN = 2,   // GPS速度/磁力计取航向
    MODE_NAVIGATION    = 3,   // 全状态导航
    MODE_FAULT         = 4    // 传感器故障降级
};
```

---

## 2. ins_calib.hpp

### 2.1 `GyroCalib` -- 陀螺零偏标定

```
工作原理: 静止检测 -> 窗口累加 -> 均值 = 零偏
```

#### 配置字段

| 字段 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `still_threshold` | float | 0.05 | 静止角速率阈值 [rad/s] |
| `still_required` | uint16_t | 50 | 连续静止样本数（触发采集） |
| `window_size` | uint16_t | 200 | 标定累加窗口样本数 |

#### 运行时状态

| 字段 | 类型 | 说明 |
|------|------|------|
| `accum[3]` | float | 累加的角度增量 [rad] |
| `bias[3]` | float | **当前零偏估计** [rad/s] |
| `total_dt` | float | 累加总时间 [s] |
| `calibrated` | bool | 标定完成标志 |

#### API

```cpp
// 每帧调用，传入 IMU 角增量
// da:      角度增量 [rad] (机体坐标系)
// dt:      积分时间 [s]
// gyro_norm: 瞬时角速率模长 [rad/s] (可预计算传入)
// 返回:    true 表示标定刚刚完成
bool update(const float da[3], float dt, float gyro_norm);

bool isStill() const;     // 当前是否静止
void reset();             // 重置全部状态
void resetKeepBias();     // 保留零偏，仅重置累加器
```

#### 标定完成后调用方动作

```cpp
// 将零偏写入状态向量
x[GBX] = calib.gyro.bias[0];
x[GBY] = calib.gyro.bias[1];
x[GBZ] = calib.gyro.bias[2];
// 重置相应协方差块为 bias_noise^2.I3
```

### 2.2 `AccelCalib` -- 加计零偏标定

```
工作原理: 加速度模值~=g 检测 -> 窗口累加 -> 均值 -> 减去重力投影 = 零偏
```

#### 配置字段

| 字段 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `still_threshold` | float | 0.1 | 加速度与 g 的允许偏差 [m/s^2] |
| `still_required` | uint16_t | 50 | 连续"静止"样本数 |
| `window_size` | uint16_t | 200 | 标定窗口样本数 |

#### 运行时状态

| 字段 | 类型 | 说明 |
|------|------|------|
| `bias[3]` | float | **当前零偏估计** [m/s^2] |
| `calibrated` | bool | 标定完成标志 |

#### API

```cpp
// 每帧调用
// dv:        速度增量 [m/s] (机体坐标系)
// dt:        积分时间 [s]
// accel_norm: 瞬时比力模长 [m/s^2] (应接近 9.81)
// 返回:      true 表示标定窗口满
bool update(const float dv[3], float dt, float accel_norm);

// 标定窗口满后调用 -- 用已知的重力方向去除重力分量
// gravity_body: 重力在机体系投影 [m/s^2] (倾斜对准后可知)
void finish(const float gravity_body[3]);

bool isStill() const;
void reset();
```

### 2.3 `MagCalib` -- 磁力计标定

```
工作原理: 运行 min/max 球心估计 (硬铁) + 恒等软铁
```

#### 配置字段

| 字段 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `field_strength_ut` | float | 50.0 | 当地地磁总强度 [μT] |
| `strength_tolerance` | float | 0.3 | 校正后强度允许偏差比例 |
| `min_samples` | uint16_t | 100 | 最少采样数 |
| `inlier_fraction` | float | 0.9 | 内点比例（预留，当前未用） |

#### 运行时状态

| 字段 | 类型 | 说明 |
|------|------|------|
| `hard_iron[3]` | float | **硬铁偏置** [μT] -- 椭球中心 |
| `soft_iron[9]` | float | **软铁矩阵** 3x3 行优先 -- 恒等=无校正 |
| `field_min[3]/max[3]` | float | 运行极值 |
| `calibrated` | bool | 标定完成标志 |

#### API

```cpp
// 每帧喂入原始磁力计数据
void update(const float mag_raw[3]);

// 定期调用（如每秒一次），从 min/max 计算硬铁偏置
// 校正后场强需在预期值的 ±tolerance 内
// 返回: true 表示标定有效
bool compute();

// 原地校正磁力计数据: mag = soft_iron . (mag - hard_iron)
void correct(float mag[3]) const;

void reset();
```

### 2.4 `CalibrationManager` -- 标定管理器

```cpp
class CalibrationManager {
public:
    GyroCalib  gyro;
    AccelCalib accel;
    MagCalib   mag;

    void   resetAll();
    bool   imuCalibrated()   const;   // gyro && accel
    bool   allCalibrated()   const;   // gyro && accel && mag

    // 单入口处理 IMU 样本
    // 返回位掩码: bit0=gyro完成, bit1=accel完成
    uint8_t processImu(const float da[3], const float dv[3], float dt);
};
```

---

## 3. ins_control.hpp

### 3.1 `InnovationGate` -- chi^2 创新门控

```
eps = y^T . S^-^1 . y  ?  chi^2(M)

判决: eps <= gate^2 -> 接受;  eps > gate^2 -> 拒绝
连续 max_consecutive_fails 次超限 -> 传感器标记异常
```

#### 配置

| 字段 | 类型 | 默认 | 说明 |
|------|------|------|------|
| `gate_sq` | float | 25.0 | 门控阈值平方 (5.0^2) |
| `max_consecutive_fails` | uint8_t | 5 | 连续超限次数 |

#### 运行时

| 字段 | 类型 | 说明 |
|------|------|------|
| `fail_count` | uint8_t | 当前连续失败计数 |

#### `GateResult`

| 字段 | 类型 | 说明 |
|------|------|------|
| `passed` | bool | 是否通过 |
| `test_ratio` | float | eps / gate^2 (<=1=通过) |
| `innovation_norm` | float | |y| (诊断用) |
| `consecutive_fails` | uint8_t | 连续失败次数 |

#### API -- 两种计算方式

```cpp
// === 对角近似 (推荐 AURIX) ===
// O(M) 复杂度，省去 3x3 求逆，保守（略多拒绝）
GateResult checkDiagonal(
    const float y[],         // 创新向量 y = z - h [M]
    const float S_diag[],    // S 的对角元素 [M]
    uint8_t M                // 量测维度
);

// === 全二次型 (精度更高) ===
// 使用 S^-^1.y，在 EKF update 中已计算，零额外开销
GateResult checkFull(
    const float y[],
    const float S_inv_y[],   // S^-^1 . y [M]
    uint8_t M
);

// 硬限幅检查 -- 创新幅值过大直接拒绝
bool hardClamp(float innovation_norm, float max_innovation) const;

void reset();   // 清零失败计数
```

### 3.2 `CovarianceMonitor` -- 协方差监控

#### 配置

| 字段 | 类型 | 默认 | 说明 |
|------|------|------|------|
| `max_diag` | float | 1e6 | 单对角元上限 |
| `max_trace` | float | 1e8 | 总迹上限 |
| `sym_tolerance` | float | 1e-4 | 对称性容差 |

#### API

```cpp
// 检查单个对角元素是否超限
bool checkDiag(float P_ii) const;

// 强制 P = (P + P^T)/2
static void forceSymmetry(float P[], uint8_t N);

// 将对角负值钳制到 min_val
static void clampNegativeDiag(float P_diag[], uint8_t N, float min_val = 1e-10f);
```

### 3.3 `SensorHealth` -- 传感器健康追踪

#### 每传感器状态 `SensorStatus`

| 字段 | 类型 | 说明 |
|------|------|------|
| `present` | bool | 启动时已检测到 |
| `healthy` | bool | 当前通过质量检查 |
| `timeout_count` | uint8_t | 连续超时计数 |
| `fault_count` | uint8_t | 连续门控失败 |
| `last_timestamp` | us_t | 上次有效数据时间 |

#### 时间窗口配置

| 字段 | 默认值 | 说明 |
|------|--------|------|
| `gps_timeout_us` | 200000 | GPS 超时 (200ms) |
| `mag_timeout_us` | 100000 | 磁力计超时 (100ms) |
| `baro_timeout_us` | 100000 | 气压计超时 (100ms) |

#### API

```cpp
// 喂入一次有效数据 -- 清除超时计数
bool feed(SensorStatus& s, us_t timestamp);   // 返回: 是否刚从超时恢复

// 每帧调用 -- 检查所有传感器是否超时
void checkTimeouts(us_t now_us);

// 记录/清除门控失败
void recordFault(SensorStatus& s);
void clearFault(SensorStatus& s);
```

### 3.4 `FilterModeCtrl` -- 模式状态机

```
INIT ──(自动)──-> TILT_ALIGN ──(静止够久)──-> HEADING_ALIGN
                                                  │
                                    ──(航向就绪)──-> NAVIGATION
                                                        │
                                        ──(故障检测)──-> FAULT ──(恢复)──-> HEADING_ALIGN
```

#### 配置

| 字段 | 类型 | 默认 | 说明 |
|------|------|------|------|
| `still_threshold_rad` | float | 0.05 | 静止角速率阈值 |
| `still_duration_s` | float | 0.5 | 需保持静止的时间 |
| `min_vel_for_heading` | float | 2.0 | GPS 航向初始化最低速度 |
| `heading_from_mag` | bool | true | true=磁力计航向, false=GPS速度航向 |

#### 运行时

| 字段 | 类型 | 说明 |
|------|------|------|
| `mode` | FilterMode | 当前状态 |
| `still_timer` | float | 静止持续时间累计 |

#### API

```cpp
// 每帧调用 -- 推进状态机
void update(float dt, float gyro_norm, float gps_speed, bool mag_healthy);

void setFault();      // 强制进入故障模式
void recover();       // 尝试恢复到 HEADING_ALIGN

bool inNav() const;       // 是否处于全导航模式
bool isAligning() const;  // 是否正在对准 (TILT 或 HEADING)
```

### 3.5 `ControlBlock` -- 统一控制块

```cpp
struct ControlBlock {
    InnovationGate    gate_pos;        // GPS 位置门控
    InnovationGate    gate_vel;        // GPS 速度门控
    InnovationGate    gate_mag;        // 磁力计门控
    InnovationGate    gate_baro;       // 气压计门控
    InnovationGate    gate_heading;    // 外部航向门控

    CovarianceMonitor cov;             // 协方差监控
    SensorHealth      sensor;          // 传感器健康
    FilterModeCtrl    mode_ctrl;       // 模式状态机
};
```

---

## 4. 快速集成示例

```cpp
#include "ins_types.hpp"
#include "ins_calib.hpp"
#include "ins_control.hpp"

using namespace ins;

// ===== 全局对象 =====
EkfParams           params = defaultEkfParams();
CalibrationManager  calib;
ControlBlock        ctrl;

// ===== 修改参数（可选） =====
void customizeParams() {
    params.imu.gyro_noise = 0.005f;      // 更好的陀螺
    params.sensor.gps_pos_xy = 1.0f;     // GPS 精度较高
    params.mag_declination_rad = -0.12f; // 当地磁偏角
    params.gps_delay_ms = 100.0f;        // GPS 延迟

    // 不需要气压计
    params.fusion_mask &= ~FUSE_BARO;
}

// ===== 传感器回调 =====
void onImu(const float da[3], const float dv[3], float dt) {
    // 1. 标定
    uint8_t calib_result = calib.processImu(da, dv, dt);
    if (calib_result & 0x01) {
        // 陀螺标定完成 -> 写入状态零偏
        x[GBX]=calib.gyro.bias[0]; x[GBY]=calib.gyro.bias[1]; x[GBZ]=calib.gyro.bias[2];
    }

    // 2. 推进模式状态机
    float gyro_norm = sqrtf(da[0]*da[0] + da[1]*da[1] + da[2]*da[2]) / dt;
    float gps_speed = lastGpsVel.norm();
    ctrl.mode_ctrl.update(dt, gyro_norm, gps_speed, calib.mag.calibrated);
}

void onGps(const GpsSample& gps) {
    ctrl.sensor.feed(ctrl.sensor.gps, gps.timestamp);
    // ... EKF 融合在 ins_ekf.hpp
}

void onMag(const MagSample& mag) {
    ctrl.sensor.feed(ctrl.sensor.mag, mag.timestamp);
    calib.mag.update(mag.data.field_ga);
    // 定期调用 calib.mag.compute()
}

// ===== 滤波主循环 =====
void ekfLoop() {
    us_t now = getCurrentTimeUs();
    ctrl.sensor.checkTimeouts(now);

    // EKF 预测步 (在 ins_ekf.hpp)
    // EKF 更新步：
    if ((params.fusion_mask & FUSE_GPS_POS) && ctrl.sensor.gps.healthy) {
        // y = z_gps_pos - h_pos(x)
        // S = HPH^T + R
        GateResult gr = ctrl.gate_pos.checkDiagonal(y, S_diag, 3);
        if (gr.passed) {
            // K = PH^TS^-^1,  x += Ky,  P = JosephForm
            ctrl.sensor.clearFault(ctrl.sensor.gps);
        } else {
            ctrl.sensor.recordFault(ctrl.sensor.gps);
        }
    }
}

// ===== 获取导航输出 =====
NavOutput getOutput() {
    NavOutput out{};
    out.filter_mode = ctrl.mode_ctrl.mode;
    out.tilt_accuracy    = sqrtf(P_diag[0] + P_diag[1]);  // 姿态精度
    out.heading_accuracy = sqrtf(P_diag[2]);
    out.vel_accuracy     = sqrtf(P_diag[VN] + P_diag[VE] + P_diag[VD]);
    out.pos_accuracy     = sqrtf(P_diag[PN] + P_diag[PE] + P_diag[PD]);
    out.sensor_health    = (ctrl.sensor.gps.healthy  ? 0x01 : 0)
                         | (ctrl.sensor.mag.healthy  ? 0x02 : 0)
                         | (ctrl.sensor.baro.healthy ? 0x04 : 0);
    return out;
}
```
