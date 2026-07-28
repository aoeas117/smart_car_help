# EKF 状态估计流程 -- 无人地面车辆 (UGV)

## 架构总览

误差状态扩展卡尔曼滤波器 (ES-EKF), 15 维误差状态 + 16 维标称状态。

```
                    +-----------+
   IMU (陀螺+加计)  |  始终在线  |  100-1000 Hz
   -----------------|           |-----------------
                    +-----------+
                                   |
   +-----------+                   |                   +-----------+
   |  磁力计   |  (可选)           v                   |  轮速计   |  (可选)
   |  3D 矢量  |------------- EKF2 核心 -------------  |  1D 速度  |
   |  20-100Hz |                   |      20-100 Hz    |           |
   +-----------+                   |                   +-----------+
                                   |
   +-----------+                   |
   |   GNSS    |  (可选)           |
   | 位置+速度 |   5-20 Hz --------+
   +-----------+
```

### 状态定义

**标称状态 (16 维)** -- 非线性传播:
```
q(w,x,y,z)     姿态四元数 (Hamilton: body -> NED)
v(n,e,d)       NED 速度 [m/s]
p(n,e,d)       NED 位置 [m] (相对于原点)
gb(x,y,z)      陀螺零偏 [rad/s]
ab(x,y,z)      加计零偏 [m/s^2]
```

**误差状态 (15 维)** -- 围绕标称状态线性化, 协方差在此空间:
```
dth(x,y,z)     旋转误差 [rad]     (3 维旋转矢量)
dv(n,e,d)      速度误差 [m/s]
dp(n,e,d)      位置误差 [m]
dgb(x,y,z)     陀螺零偏误差 [rad/s]
dab(x,y,z)     加计零偏误差 [m/s^2]
```

**误差注入** (每次修正后):
```
q  = q (*) exp(dth)       (Hamilton 乘积 + 指数映射)
v  += dv                  (线性加法)
p  += dp
gb += dgb
ab += dab
```
然后误差隐式归零: `dx = 0`。

### 传感器配置 (融合掩码)

```c
FUSE_GPS_POS     = 1u << 0   // GPS 位置 (3D NED)
FUSE_GPS_VEL     = 1u << 1   // GPS 速度 (3D NED)
FUSE_MAG         = 1u << 2   // 磁力计 (3D 机体矢量)
FUSE_WHEEL_ODOM  = 1u << 3   // 轮速计 (1D 前向速度)

// 默认: fusion_mask = 0x00  (纯惯性 + 重力修正)
// 全开: fusion_mask = 0x0F  (GPS + 磁力计 + 轮速计)
```

---

## 1. 预测步 (每个 IMU 采样)

```
IMU 采样到达:
  da[3] = 陀螺积分 [rad]   (机体坐标系)
  dv[3] = 加计积分 [m/s]   (机体坐标系)
  dt    = 采样周期 [s]
       |
       v
  [1] 圆锥/划桨补偿 (ImuIntegrator)
      - 多子样累积, 圆锥交叉项和划桨修正
      - 输出: 补偿后的 da, dv
       |
       v
  [2] 零偏修正
      da_corrected = da - nominal.gb * dt
      dv_corrected = dv - nominal.ab * dt
       |
       v
  [3] 标称状态传播 (propagateNominal)
      q' = q (*) exp(da_corrected/2)            -- 精确四元数积分
      v' = v + R(q)*dv_corrected + g_ned*dt     -- NED 系重力补偿
      p' = p + v*dt + 0.5*dv_ned*dt             -- 梯形位置积分
      gb, ab: 恒定 (通过过程噪声 Q 建模)
       |
       v
  [4] 误差协方差传播
      Phi = computePhi(q, da_corrected, dt)  -- 15x15 状态转移
      Q   = computeQ(params, dt)              -- 15x15 过程噪声 (对角)
      P   = Phi * P * Phi^T + Q
       |
       v
  [5] 强制对称, 钳位负对角线
```

### 过程噪声 (Q 矩阵)

| 分块 | 公式 | 来源 |
|------|------|------|
| Q_dth    | gyro_noise^2 * dt | 陀螺白噪声 |
| Q_dv     | accel_noise^2 * dt | 加计白噪声 |
| Q_dp     | Q_dv * dt^2 / 3 | 速度积分传播 |
| Q_dgb    | gyro_bias_p_noise^2 * dt | 陀螺零偏随机游走 |
| Q_dab    | accel_bias_p_noise^2 * dt | 加计零偏随机游走 |

### Phi 矩阵结构 (一阶)

```
        dth      dv       dp       dgb      dab
dth   I-[w]xdt    0        0     -I*dt      0
dv       0        I        0       0     -R(q)*dt
dp       0      I*dt       I       0        0
dgb      0        0        0       I        0
dab      0        0        0       0        I
```

其中 [w]x 是 da/dt 的斜对称矩阵, R(q) 是 body-to-NED DCM。

---

## 2. 重力修正 (静止时始终在线)

核心重力修正通过 `applyVehicleConstraints()` 实现三级级联:

```
After predict():
       |
       v
  stillness_level = still_det.update(gyro_norm, accel_norm, dt)
       |
       +-- level=0 (运动中):  无约束, 纯 IMU 预测
       |
       +-- level=1 (疑似静止, <0.3s):  仅重力融合
       |       |
       |       v
       |   fuseGravity():
       |     从比力构造观测四元数 q_meas (roll, pitch, yaw_pred)
       |     q_err = q_pred^(-1) * q_meas → 旋转矢量创新 y
       |     H = [I_3 | 0_3x12] → 直接观测 δθ
       |     R = 0.005^2 * I_3 [rad^2]
       |       |
       |       效果: 通过旋转矢量直接修正 roll/pitch
       |
       +-- level=2 (确认静止, >=0.3s):  完整级联
               |
               +-- fuseGravity()           -- roll/pitch 四元数创新融合
               +-- fuseZeroVelocity()      -- v=[0,0,0] 约束 δv
               +-- fuseZeroAngularRate()   -- ω=[0,0,0] 观测 δgb
               +-- 每 0.5s 硬对准          -- 直接重置 roll/pitch 四元数
```

### 静止检测

两个条件同时满足:
```
|gyro|  < 0.03 rad/s   (~1.7 deg/s)
||accel| - g| < 0.3 m/s^2  (~30 mg)
```

必须持续 0.3s 才进入"确认静止" (ZUPT+ZARU 生效)。

### 每确认静止帧的约束

| 约束 | 观测量 | 预测量 | 修正量 |
|------|--------|--------|--------|
| 重力 (3D) | q_meas (roll+pitc+yaw_pred) | q_nominal | δθ (roll/pitch) |
| ZUPT (3D) | [0,0,0] | v_nominal | δv, 间接 δθ |
| ZARU (3D) | [0,0,0] | gb_nominal | δgb (陀螺零偏) |

---

## 3. 可选传感器融合

### 3.1 轮速计 (1D 前向速度)

```
观测模型:
  z = wheel_speed_ms                         [m/s]  (机体前向速度)
  h = col0(R)^T * v_ned                              (NED速度→机体x)
    = R(0,0)*vn + R(1,0)*ve + R(2,0)*vd

雅可比 H (1x15):
  dth: [0, -vz_body, vy_body]                       (roll/pitch 耦合)
  dv:  [R(0,0), R(1,0), R(2,0)]                     (速度投影)
  dp/dgb/dab: 全零

噪声: 0.05 m/s (车载编码器)
门控: 5.0 (1-DOF chi^2)
```

**速度自适应噪声:**
- |speed| >= 0.5 m/s: σ = 0.05 m/s (正常运行)
- |speed| < 0.5 m/s: σ = 0.10 m/s (编码脉冲稀疏)
- |speed| < 0.1 m/s: 跳过融合 (量化误差占主导)

### 3.2 磁力计 (3D 磁场矢量)

```
观测量:  z = mag_body [uT]
预测量:  h = R(q)^T * mag_ref_ned
雅可比:  H = [[h]x | 0_3x12]  (与重力矢量融合同构)
噪声:    mag_xy = 3.0 uT, mag_z = 4.0 uT
门控:    5.0 (3-DOF chi^2)

保护:
  - |roll| > 70° 或 |pitch| > 70°: 跳过融合
  - 融合前施加硬铁/软铁校正
```

### 3.3 GPS 位置 + 速度 (3D NED)

```
位置 (fuseGpsPos):
  z = GPS经纬高 -> NED 位置
  h = nominal.p [pn, pe, pd]
  H = [0_3 | 0_3 | I_3 | 0_3 | 0_3]
  R = max(GPS精度^2, 底限^2)
  门控: 5.0 (3-DOF)

速度 (fuseGpsVel):
  z = GPS NED 速度 [vn, ve, vd]
  h = nominal.v
  H = [0_3 | I_3 | 0_3 | 0_3 | 0_3]
  R = max(sacc^2, 底限^2)
  门控: 5.0 (3-DOF)

质量检查:
  - fix_type >= 3 (3D定位)
  - num_sats >= 5
  - pdop <= 10
```

---

## 4. 初始化流程

```
上电
    |
    v
MODE_INIT
    |-- 重置标称状态: q=(1,0,0,0), v=0, p=0, gb=0, ab=0
    |-- 重置协方差 P: tilt=0.25^2, heading=π^2, vel=1, pos=100, gb=0.01, ab=0.1
    |
    +--> MODE_TILT_ALIGN
            |
            |-- 每帧 IMU: 检查 gyro_norm < still_threshold_rad
            |   累积 still_timer += dt
            |
            |-- still_timer >= still_duration_s (默认 5s)?
            |       YES --> MODE_HEADING_ALIGN
            |       NO  --> 继续累积
            |
            v
    MODE_HEADING_ALIGN
            |
            |-- 从加速度计计算初始 roll/pitch:
            |     取反比力得重力方向
            |     保存 IMU 安装姿态 (mounting)
            |     车体姿态初始化为单位四元数 (水平)
            |
            |-- 立即进入: MODE_NAVIGATION
            |   (航向/yaw 由磁力计或 GPS 速度提供, 若不可用则为 0)
            |
            v
    MODE_NAVIGATION
            |
            |-- 每帧 IMU: predict() + applyVehicleConstraints()
            |-- 可选融合 (如配置): GPS, 磁力计, 轮速计
            |
            v
    MODE_FAULT (协方差爆炸或持续门控拒绝)
            |-- 仅预测, 不融合
            |-- 协方差稳定后自动恢复
```

---

## 5. 状态机

```
                    +------+
                    | INIT |
                    +--+---+
                       | 重置 EKF
                       v
                 +-----+------+
                 | TILT_ALIGN |  <-- 加计→重力→roll/pitch 对准
                 +-----+------+
                       | 静止 5s
                       v
               +-------+--------+
               | HEADING_ALIGN  |  <-- 自动进入 NAV
               +-------+--------+
                       |
                       v
                 +-----+------+
                 | NAVIGATION |  <-- 全状态 EKF + 所有传感器
                 +-----+------+
                       | 协方差爆炸
                       v
                 +-----+------+
                 |   FAULT    |  <-- 仅预测, 自动恢复
                 +------------+
```

---

## 6. 参数调优指南 (ICM-42688-P)

### IMU 噪声 (来自 datasheet)

| 参数 | 值 | 来源 |
|------|-----|------|
| gyro_noise | 0.005 rad/s | 2.8 mdps/√Hz × √(ODR) |
| accel_noise | 0.03 m/s^2 | 70 μg/√Hz × √(ODR) |
| gyro_bias_p_noise | 0.00003 rad/s/√s | 3.5 deg/hr 零偏不稳定性 |
| accel_bias_p_noise | 0.0005 m/s^2/√s | 40 μg 零偏不稳定性 |

### 静止检测

| 参数 | 值 | 依据 |
|------|-----|------|
| still_threshold_rad | 0.03 rad/s | ~10× 陀螺噪声底限 |
| GRAVITY_STILL_THRESH | 0.3 m/s^2 | ~10× 加计噪声底限 |
| required_time | 0.3 s | 城市车辆制动时间 |

### 重力/ZUPT/ZARU 噪声

| 参数 | 值 | 依据 |
|------|-----|------|
| GRAVITY_ATT_NOISE | 0.005 rad | 加计静止时角度估计精度 ~0.3° |
| ZUPT_NOISE | 0.01 m/s | 静止时速度精确为 0 |
| ZARU_NOISE | 0.001→0.00002 rad/s | 静止越久越低, 自适应衰减 |

### 轮速计噪声

| 参数 | 值 | 条件 |
|------|-----|------|
| 标准 | 0.05 m/s | speed >= 0.5 m/s |
| 低速 | 0.10 m/s | speed < 0.5 m/s |
| 跳过 | 0.1 m/s | 低于此值跳过融合 |

### 创新门控 (Chi-Squared)

| 参数 | DOF | 门控 | P(接受) |
|------|-----|------|---------|
| gate_pos/vel/mag/gravity | 3 | 5.0 | 99.9% |
| gate_wheel_odom | 1 | 5.0 | 97.5% |

---

## 7. 典型数据流 (示例: UGV + 轮速计 + GPS)

```
时间  IMU(1kHz)     轮速(50Hz)    GPS(10Hz)     EKF 动作
----  ----------     -----------    ---------     ----------
0.0   da,dv#1                                    predict #1, 静止检测
0.1   da,dv#2       speed=0.0                    predict #2, 重力融合
0.2   da,dv#3                                    predict #3, 重力融合
0.3   da,dv#4       speed=0.0                    predict #4, 确认静止
                                                  → 重力 + ZUPT + ZARU
0.5   da,dv#5                       pos,vel      predict #5, GPS 位置+速度融合
      ...                                         重力 + ZUPT (静止)
1.0   ...            speed=0.5                    车辆开始运动
      ...                                         仅重力融合 (gyro>0)
2.0   da,dv#21       speed=3.2      pos,vel      predict + 轮速计 + GPS
      ...                                         (运动中, 无静止约束)
```

---

## 8. 栈内存预算

| 组件 | 大小 |
|------|------|
| NominalState (q+v+p+gb+ab) | ~64 B |
| 协方差 P (15×15 float) | 900 B |
| ImuIntegrator 状态 | ~80 B |
| ControlBlock (门控, 健康, 模式) | ~200 B |
| StillnessDetector | ~16 B |
| ImuSample (栈临时) | ~64 B |
| fuseInnovation 临时变量 (3D) | ~2 KB |
| **峰值总计** | **~3.5 KB** |

所有矩阵使用栈分配, 无堆使用。
