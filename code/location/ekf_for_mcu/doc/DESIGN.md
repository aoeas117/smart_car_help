# EKF2 INS 模块设计文档

> 面向无人地面车辆 (UGV) 的误差状态 EKF。PX4 EKF2 架构，AURIX TC26x 嵌入式平台。

---

## 目录

1. [架构总览](#1-架构总览)
2. [文件组织](#2-文件组织)
3. [传感器数据类型](#3-传感器数据类型)
4. [预测步](#4-预测步)
5. [重力修正 (始终在线)](#5-重力修正-始终在线)
6. [可选传感器融合](#6-可选传感器融合)
7. [滤波器模式状态机](#7-滤波器模式状态机)
8. [API 使用示例](#8-api-使用示例)
9. [关键设计决策](#9-关键设计决策)

---

## 1. 架构总览

```
                    ekf_for_mcu/
                    +-- estimator_interface.h    状态索引、类型、参数
                    +-- covariance.h             预测: Phi, Q, propagateNominal
                    +-- coning_sculling.h        IMU 积分器 (圆锥/划桨补偿)
                    +-- control.h                门控、协方差监控、模式控制
                    +-- calib.h                  陀螺/加计/磁力计在线标定
                    +-- ekf.h                    EKF 主类 (predict + correct)
                    |
                    +-- gravity_fusion.h         重力矢量融合 (静止门控)
                    +-- vehicle_constraints.h    ZUPT + ZARU + 静止检测器
                    +-- wheel_odom_fusion.h      轮速计 1D 前向速度融合
                    |
                    +-- gps_fusion.h             GPS 位置 + 速度融合
                    +-- gps_control.h            GPS 数据质量检查
                    +-- mag_fusion.h             磁力计 3D 矢量融合
                    +-- mag_control.h            磁力计倾角保护
                    |
                    +-- ins_c_api.h / .cpp       C 兼容 API 封装
                    +-- ekf_for_mcu.h            总头文件 (include this)
                    +-- ESTIMATION_FLOW.md       详细估计流程文档
                    +-- DESIGN.md                本文档
```

**支持的传感器:**
| 传感器 | 状态 | 测量量 |
|--------|------|--------|
| IMU (陀螺 + 加计) | 始终在线 | 角度增量、速度增量 |
| 重力修正 | 始终在线 | 静止门控 ZUPT + 重力 + ZARU |
| 轮速计 | 可选 (FUSE_WHEEL_ODOM) | 1D 机体前向速度 |
| 磁力计 | 可选 (FUSE_MAG) | 3D 机体磁场矢量 |
| GPS | 可选 (FUSE_GPS_POS, FUSE_GPS_VEL) | 3D NED 位置 + 速度 |

**默认模式:** 纯惯性导航 + 重力静止修正。无需任何额外传感器即可运行。

---

## 2. 文件组织

### 核心文件 (始终需要)

| 文件 | 用途 | PX4 对应 |
|------|------|----------|
| `estimator_interface.h` | 状态索引 (State/ErrState), 传感器类型, EkfParams, FusionMask, StillnessDetector, NavOutput | `estimator_interface.h` |
| `covariance.h` | propagateNominal(), computePhi(15x15), computeQ(15x15), NominalState | `covariance.cpp` |
| `coning_sculling.h` | ImuIntegrator: 三子样圆锥 + 划桨补偿 | PX4 ImuIntegrator |
| `control.h` | InnovationGate, CovarianceMonitor, SensorHealth, FilterModeCtrl, ControlBlock | `control.cpp` |
| `calib.h` | GyroCalib, AccelCalib, MagCalib, CalibrationManager | (PX4 内部) |
| `ekf.h` | Ekf 类: predict(), applyCorrection(), fuseInnovation(), doTiltAlign(), getOutput() | `ekf.h` |

### 重力与车辆约束 (始终在线)

| 文件 | 用途 |
|------|------|
| `gravity_fusion.h` | fuseGravity(): 3D 比力观测量 -> delta-theta 修正 |
| `vehicle_constraints.h` | StillnessDetector, fuseZeroVelocity() (ZUPT), fuseZeroAngularRate() (ZARU), applyVehicleConstraints() |

### 可选传感器融合

| 文件 | 传感器 | 测量维度 |
|------|--------|----------|
| `wheel_odom_fusion.h` | 轮速编码器 | 1D (机体 x 轴速度) |
| `gps_fusion.h` | GNSS | 3D 位置 + 3D 速度 |
| `gps_control.h` | GNSS 质量 | fix_type, sats, DOP |
| `mag_fusion.h` | 磁力计 | 3D (机体磁场矢量) |
| `mag_control.h` | 磁力计质量 | 倾角保护 |

### API 与文档

| 文件 | 用途 |
|------|------|
| `ins_c_api.h` | C 兼容结构体与函数声明 |
| `ins_c_api.cpp` | C API 实现 (静态 Ekf 实例) |
| `ekf_for_mcu.h` | 总头文件: 按正确顺序包含所有模块 |
| `ESTIMATION_FLOW.md` | 详细估计流程、数学推导、参数调优 |
| `DESIGN.md` | 架构与设计决策 (本文档) |

---

## 3. 传感器数据类型

### IMU (始终在线)
```c
typedef struct {
    uint32_t timestamp_us;
    float    da[3];          // [rad]  角度增量 (机体坐标系)
    float    dv[3];          // [m/s]  速度增量 (机体坐标系)
    float    dt_angle;       // [s]    角度积分时间
    float    dt_velocity;    // [s]    速度积分时间
} ins_imu_data_t;
```

### 轮速计 (可选)
```c
typedef struct {
    uint32_t timestamp_us;
    float    speed_ms;       // [m/s]  前向速度 (机体坐标系)
} ins_wheel_odom_data_t;
```

### 磁力计 (可选)
```c
typedef struct {
    uint32_t timestamp_us;
    float    field_ga[3];    // [uT]  机体坐标系
} ins_mag_data_t;
```

### GPS (可选)
```c
typedef struct {
    uint32_t timestamp_us;
    double   lat, lon;       // [deg]
    float    alt_msl;        // [m]    海拔高度 (MSL)
    float    vel_ned[3];     // [m/s]  NED 速度
    float    hacc, vacc, sacc;  // 1-sigma 精度
    uint8_t  fix_type;       // 3=3D, 4=RTK-浮点, 5=RTK-固定
    uint8_t  num_sats;       // 卫星数
} ins_gps_data_t;
```

---

## 4. 预测步

每个 IMU 采样驱动一次预测:

```
da, dv (机体坐标系)
    |
    v
[1] ImuIntegrator: 圆锥/划桨补偿
[2] 去偏: da -= gb*dt, dv -= ab*dt
[3] propagateNominal():
      q' = q (*) exp(da/2)            (四元数积分)
      v' = v + R(q)*dv + g*dt         (NED 系重力补偿)
      p' = p + v*dt + 0.5*dv_ned*dt   (梯形位置积分)
[4] computePhi(q, da, dt) -> 15x15 状态转移矩阵
[5] computeQ(params, dt)  -> 15x15 过程噪声矩阵
[6] P = Phi * P * Phi^T + Q
```

### 过程噪声 Q 矩阵 (对角阵)

| 分块 | 公式 | 来源 |
|------|------|------|
| Q_dth  | gyro_noise^2 * dt | 陀螺白噪声 |
| Q_dv   | accel_noise^2 * dt | 加计白噪声 |
| Q_dp   | Q_dv * dt^2 / 3 | 速度积分传播 |
| Q_dgb  | gyro_bias_p_noise^2 * dt | 陀螺零偏随机游走 |
| Q_dab  | accel_bias_p_noise^2 * dt | 加计零偏随机游走 |

### Phi 矩阵结构 (一阶近似)

```
        dth      dv       dp       dgb      dab
dth   I-[w]xdt    0        0     -I*dt      0
dv       0        I        0       0     -R(q)*dt
dp       0      I*dt       I       0        0
dgb      0        0        0       I        0
dab      0        0        0       0        I
```

其中 [w]x 是 da/dt 的斜对称矩阵, R(q) 是 body-to-NED 方向余弦矩阵。

---

## 5. 重力修正 (始终在线)

predict() 之后每帧运行静止检测级联:

```
stillness_level = still_det.update(|gyro|, |accel|, dt)

Level 0 (运动中):
    -> 无约束, 纯 IMU 预测

Level 1 (疑似静止, <0.3s):
    -> 仅 fuseGravity()
       z = accel_body  |  h = R^T * g_ned  |  H = [[h]_x | 0]
       效果: 直接修正 dth (roll/pitch)

Level 2 (确认静止, >=0.3s):
    -> fuseGravity()         (dth roll/pitch 直接修正)
    -> fuseZeroVelocity()    (dv 归零 + dth 间接修正)
    -> fuseZeroAngularRate() (dgb 陀螺零偏观测)
    每确认静止帧 = 9 个标量约束
```

**静止检测阈值:** |gyro| < 0.03 rad/s AND ||accel| - g| < 0.3 m/s^2 持续 0.3s。

### 三级约束对比

| 约束 | 观测量 | 预测量 | 直接修正 | 间接修正 | 噪声 [1σ] |
|------|--------|--------|----------|----------|-----------|
| Gravity (3D) | accel_body | R^T * g_ned | dth (roll/pitch) | dab | 0.01 m/s^2 |
| ZUPT (3D) | [0,0,0] | v_nominal | dv (3轴速度) | dth, dab | 0.01 m/s |
| ZARU (3D) | [0,0,0] | gb_nominal | dgb (陀螺零偏) | dth (防漂移) | 0.001 rad/s |

---

## 6. 可选传感器融合

### 轮速计 (1D 前向速度)
```
观测量:  z = wheel_speed
预测量:  h = col0(R)^T * v_ned
         = R(0,0)*vn + R(1,0)*ve + R(2,0)*vd
雅可比:  H(1x15):
           dth: [0, -vz_body, vy_body]  (仅 roll/pitch 敏感)
           dv:  [R(0,0), R(1,0), R(2,0)]
           其他: 全零
噪声:    0.05 m/s (正常速度), 0.10 m/s (低速 <0.5 m/s)
门控:    5.0 (1-DOF chi^2)
```

**速度自适应噪声:**
- |speed| >= 0.5 m/s: σ = 0.05 m/s (正常运行)
- |speed| < 0.5 m/s: σ = 0.10 m/s (编码器脉冲稀疏)
- |speed| < 0.1 m/s: 跳过融合 (量化误差占主导)

### GPS 位置 (3D NED)
```
观测量:  z = GPS 经纬高 -> NED 位置
预测量:  h = nominal.p [pn, pe, pd]
雅可比:  H: H(DPN..DPD) = I_3, 其余为零
噪声:    R = max(GPS_hacc^2, base_xy^2) 水平
            max(GPS_vacc^2, base_z^2)   垂直
门控:    5.0 (3-DOF)
质量检查: fix_type >= 3, num_sats >= 5, pdop <= 10
```

### GPS 速度 (3D NED)
```
观测量:  z = GPS NED 速度 [vn, ve, vd]
预测量:  h = nominal.v
雅可比:  H: H(DVN..DVD) = I_3, 其余为零
噪声:    max(sacc^2, base_vel^2)
门控:    5.0 (3-DOF)
```

### 磁力计 (3D 磁场矢量)
```
观测量:  z = mag_body [uT]
预测量:  h = R(q)^T * mag_ref_ned
雅可比:  H = [[h]_x | 0_3x12]  (与重力融合同构)
噪声:    mag_xy = 3.0 uT, mag_z = 4.0 uT
门控:    5.0 (3-DOF)
保护:    |pitch| > 70° 或 |roll| > 70° 时跳过融合
标定:    融合前施加 hard/soft-iron 校正
```

---

## 7. 滤波器模式状态机

```
INIT -> TILT_ALIGN -> HEADING_ALIGN -> NAVIGATION -> FAULT
                                              ^          |
                                              +----------+ (自动恢复)
```
- **INIT**: 上电, 重置 Ekf 到默认状态
- **TILT_ALIGN**: 等待静止; 累积 still_duration_s 秒后, 用加计计算初始 roll/pitch
- **HEADING_ALIGN**: 自动进入 NAV (yaw 从磁力计获取或初始化为 0)
- **NAVIGATION**: 全状态 EKF: predict + 重力修正 + 可选传感器
- **FAULT**: 协方差爆炸 -> 仅预测不更新, 协方差恢复后自动回到 NAV

---

## 8. API 使用示例

```c
#include "ins_c_api.h"

void core0_main(void) {
    // 1. 配置参数 (NULL = 使用默认值)
    ins_params_t p = {0};
    p.gyro_noise = 0.005f;          // ICM-42688-P 调优值
    p.fusion_mask = FUSE_WHEEL_ODOM;  // 可选: 使能轮速计
    // p.fusion_mask = FUSE_GPS_POS | FUSE_GPS_VEL | FUSE_MAG | FUSE_WHEEL_ODOM;
    ins_init(&p);

    // 2. 主循环
    while (1) {
        // ---- IMU (必须, 每帧调用) ----
        ins_imu_data_t imu;
        imu_read(&imu);              // 从 ICM-42688 驱动读取
        ins_feed_imu(&imu);          // 预测 + 重力修正

        // ---- 轮速计 (可选) ----
        if (wheel_odom_ready) {
            ins_wheel_odom_data_t odom;
            odom_read(&odom);
            ins_feed_wheel_odom(&odom);
        }

        // ---- GPS (可选) ----
        if (gps_ready) {
            ins_gps_data_t gps;
            gps_read(&gps);
            ins_feed_gps(&gps);
        }

        // ---- 磁力计 (可选) ----
        if (mag_ready) {
            ins_mag_data_t mag;
            mag_read(&mag);
            ins_feed_mag(&mag);
        }

        // ---- 获取导航输出 ----
        ins_nav_output_t nav;
        ins_get_output(&nav);
        // nav.euler[0..2] = roll, pitch, yaw [rad]
        // nav.vn, ve, vd   = NED 速度 [m/s]
        // nav.pn, pe, pd   = NED 位置 [m]
    }
}
```

---

## 9. 关键设计决策

### 误差状态 EKF (非直接 EKF)
姿态误差用 3D 旋转矢量 dth 表示, 而非 4D 四元数:
- 协方差: 15x15 (900 bytes) vs 16x16 (1024 bytes), 节省 12% 内存
- 雅可比精确: 矢量观测的 H = [h]x, 无需近似
- 误差注入: q = q (*) exp(dth), 保证四元数始终在单位球面上

### Joseph 形式协方差更新
P = (I-KH)*P*(I-KH)^T + K*R*K^T

相比标准形式 P = (I-KH)*P, Joseph 形式保证协方差矩阵的对称正定性, 对含入误差不敏感, 适合单精度浮点嵌入式平台。

### 重力修正采用 ZUPT 级联 (PX4 风格)
不直接融合加速度计读数修正姿态 (非线性 H), 而是:
1. fuseGravity (比力观测) -> 立即修正 dth (roll/pitch)
2. fuseZeroVelocity (ZUPT) -> dv 归零 + 通过 P(dv,dth) 交叉相关间接修正 dth
3. fuseZeroAngularRate (ZARU) -> 观测 dgb 陀螺零偏

这比纯重力融合更稳健, 因为 ZUPT 的 H = [0|I|0|0|0] 是恒定矩阵, 条件数良好, 不依赖当前姿态。

### 栈内存分配
所有矩阵均为栈上分配, 不使用堆。峰值栈使用 ~3.5 KB。Ekf 实例为静态全局变量, 驻留在 .bss 段。

### TASKING cctc 兼容性
- 无反模板偏特化 (SquareMatrix 求逆使用函数重载替代)
- 无需要 size_t 的前向声明
- constexpr 索引使用 uint8_t, 不使用 size_t
- 使用 static constexpr 确保编译期常量求值
