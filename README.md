# Matrix Test — 基于 AURIX TC264D 的自主车辆平台

> **平台**: Infineon AURIX TC264D (双核 TriCore) | **IDE**: ADS v1.10.2 | **编译链**: TASKING
> **传感器**: ICM-42688-P IMU + T0009 (u-blox M9) GPS + 增量/绝对编码器
> **通信**: ANO 协议 (遥控/遥测) + RCP 协议 (JSON 配置/高速数据)

---

## 目录

1. [项目架构总览](#1-项目架构总览)
2. [定位 EKF 融合定位系统](#2-定位-ekf-融合定位系统)
3. [底盘控制器设计](#3-底盘控制器设计)
4. [Protocol 协议栈](#4-protocol-协议栈)
5. [数据流与调度时序](#5-数据流与调度时序)
6. [文件索引](#6-文件索引)

---

## 1. 项目架构总览

### 1.1 硬件平台与双核分工

```
┌──────────────────────────────────────────────────────────────────┐
│                    Infineon AURIX TC264D                         │
│                                                                  │
│  ┌─────────── Core-0 (cpu0) ───────────┐  ┌── Core-1 (cpu1) ──┐ │
│  │  • 系统时钟初始化                     │  │  • IMU 初始化       │ │
│  │  • 调试串口 (UART0)                  │  │  • GPS 初始化       │ │
│  │  • 底盘控制 (motor/encoder/PID)       │  │  • EKF 对准+导航   │ │
│  │  • 遥控接收 (UART2, ANO)              │  │  • 1kHz 传感器采集 │ │
│  │  • 遥测发送 (UART0)                   │  │                    │ │
│  └──────────────────────────────────────┘  └────────────────────┘ │
│                                                                  │
│  ┌────────────── 共享外设 ──────────────┐                        │
│  │ TIM4/TIM5 编码器 | SPI0 IMU+舵机编码器 │                       │
│  │ UART0 调试 | UART1 摄像头 | UART2 遥控 │                      │
│  │ UART3 GPS | ATOM PWM (3ch 电机)       │                       │
│  └───────────────────────────────────────┘                       │
└──────────────────────────────────────────────────────────────────┘
```

- **Core-0** 入口: [`user/cpu0_main.c`](user/cpu0_main.c) — 系统初始化 + 底盘控制主循环 + 遥测
- **Core-1** 入口: [`user/cpu1_main.c`](user/cpu1_main.c) — 传感器采集 + EKF 解算
- **双核同步**: `cpu_wait_event_ready()` 等待就绪

### 1.2 代码分层架构

```
user/                           ← 应用入口 + ISR
  cpu0_main.c / cpu1_main.c     ← 双核 main()
  isr.c / isr_config.h          ← 全中断服务例程 (PIT/UART/EXTI/DMA)

code/                           ← 核心算法模块
├── control/                    ← 底盘控制子系统 (12 个模块)
│   ├── control_user.*          ← 顶层应用调度 + 模式状态机
│   ├── control_chassis.*       ← 底盘协调器 (统一运动接口)
│   ├── control_motor.*         ← 三路 DC 电机 PWM 驱动
│   ├── control_encoder.*       ← 增量+绝对编码器驱动
│   ├── control_speed.*         ← 后轮增量式 PID 速度控制器
│   ├── control_steer.*         ← 舵机位置 PID 控制器
│   ├── control_bicycle.*       ← 自行车模型运动学 (逆解+正解+里程计)
│   ├── control_path.*          ← Pure Pursuit 路径跟踪
│   ├── control_pid.*           ← 通用位置式 PID
│   ├── control_fuzzy.*         ← 模糊 PID 自动调参
│   ├── control_filiter.*       ← 滤波器库 (滑动/低通/卡尔曼)
│   ├── control_remote.*        ← ANO 遥控接收+控制量映射
│   └── control_heading.*       ← 航向控制
│
├── location/                   ← 定位子系统
│   ├── ins_middleware.*         ← INS 中间件: IMU/GPS/EKF 统一管理
│   ├── icm42688.*              ← ICM-42688-P IMU 驱动 (SPI)
│   ├── t0009_gps.*             ← T0009 (u-blox M9) GPS 驱动 (UBX)
│   ├── nav_location.*          ← (已废弃, 由 ins_middleware 替代)
│   ├── ekf_for_mcu/            ← EKF2 核心库 (PX4 风格)
│   │   ├── estimator_interface.h  ← 状态定义/传感器类型/参数/噪声估计
│   │   ├── ekf.h                   ← EKF 主类: predict/correct/fuseInnovation/align
│   │   ├── covariance.h            ← 误差状态转移矩阵 Phi + 过程噪声 Q
│   │   ├── coning_sculling.h       ← 圆锥/划桨运动补偿
│   │   ├── control.h               ← 创新门控/协方差监控/传感器健康/模式控制
│   │   ├── calib.h                 ← IMU/磁力计/加计在线标定
│   │   ├── gps_fusion.h            ← GPS 位置+速度+航向融合 (3D+3D+1D)
│   │   ├── mag_fusion.h            ← 磁力计 3D 矢量融合
│   │   ├── gravity_fusion.h        ← 重力矢量融合 (静止姿态观测)
│   │   ├── vehicle_constraints.h   ← ZUPT+ZARU+静止约束
│   │   ├── wheel_odom_fusion.h     ← 轮速计 1D 前进速度融合
│   │   ├── gps_control.h           ← GPS 质量分级/PDOP 缩放/速度航向门控
│   │   ├── mag_control.h           ← 磁力计倾斜门控
│   │   ├── ins_c_api.*             ← C API 封装 (C++ → C)
│   │   └── doc/                    ← 内部设计文档
│   └── matrix_for_mcu/             ← 嵌入式矩阵运算库 (C++ template)
│       ├── Matrix.hpp / SquareMatrix.hpp / Vector.hpp / Vector3.hpp
│       ├── Quaternion.hpp / Euler.hpp / Dcm.hpp
│       └── Scalar.hpp / Slice.hpp
│
└── protocol/                   ← 通信协议栈
    ├── protocol_dispatcher.*    ← 协议分发中间层 (帧头识别+路由)
    ├── ano_send.* / ano_receive.*  ← ANO 协议收/发
    ├── rcp_message.*            ← RCP JSON 消息队列
    ├── rcp_Category.* / rcp_Tag.* ← RCP 数据结构注册表
    ├── rcp_user.*               ← RCP 用户层接口 (串口帧打包)
    ├── cJSON.* / cJSON_Utils.*  ← JSON 解析库
    └── MemPool.*                ← 内存池

libraries/                      ← 底层驱动库
├── infineon_libraries/          ← Infineon iLLD + SFR 寄存器定义
│   ├── iLLD/TC26B/Tricore/      ← 外设驱动 (GTM/ASCLIN/VADC/CCU6/...)
│   └── Service/CpuGeneric/      ← BSP/Math/If 服务层
└── zf_common/                   ← SEEKFREE 开源库封装层
```

### 1.3 核心数据流

```
                              ┌──────────────────────────┐
   ICM-42688-P  ──SPI──→     │                          │
   T0009 GPS    ──UART──→    │   ins_middleware          │
   增量编码器    ──TIM──→    │   (IMU+GPS+EKF管理)       │
   绝对编码器    ──SPI──→    │                          │
                              └───────┬──────────────────┘
                                      │ nav state (quat/euler/vel/pos)
                                      ▼
                              ┌──────────────────────────┐
   ANO 遥控     ──UART──→    │   control_user            │
                              │   (模式状态机 + 调度)      │
                              └───────┬──────────────────┘
                                      │ (v,ω) / wheel_speed+steer
                                      ▼
                              ┌──────────────────────────┐
                              │   control_chassis         │
                              │   ┌──────┐  ┌──────────┐ │
                              │   │bicycle│  │speed PID │ │
                              │   │逆/正解│  │+steer PID│ │
                              │   └──────┘  └──────────┘ │
                              └───────┬──────────────────┘
                                      │ PWM duty (signed, ±5000)
                                      ▼
                              ┌──────────────────────────┐
                              │   control_motor           │
                              │   3ch PWM → DC motors     │
                              └──────────────────────────┘
```

---

## 2. 定位 EKF 融合定位系统

### 2.1 系统概述

基于 PX4 EKF2 架构的 **15 维误差状态扩展卡尔曼滤波器** (Error-State EKF)，运行在 MCU 平台上。

- **名义状态** (16D): 四元数 q(4) + 速度 v(3) + 位置 p(3) + 陀螺零偏 gb(3) + 加计零偏 ab(3)
- **误差状态** (15D): δθ(3) + δv(3) + δp(3) + δgb(3) + δab(3)
- **协方差矩阵**: 15×15 float

**参考文件**:
- 状态定义: [`code/location/ekf_for_mcu/estimator_interface.h`](code/location/ekf_for_mcu/estimator_interface.h):53-74
- EKF 主类: [`code/location/ekf_for_mcu/ekf.h`](code/location/ekf_for_mcu/ekf.h):55-667
- 误差传播: [`code/location/ekf_for_mcu/covariance.h`](code/location/ekf_for_mcu/covariance.h)

### 2.2 传感器数据流向

```
                    ┌─ ICM-42688-P ───────────────────────────────────────┐
                    │  SPI 24MHz, 250dps/8g, 1kHz LN Low-Noise 模式       │
                    │  raw ADC → gyro_rad[3] + accel_ms2[3]               │
                    └──────────────────────┬──────────────────────────────┘
                                           │ icm42688_read_phy()
                                           ▼
              ┌───────────────────────────────────────────────────┐
              │  ins_middleware.c                                 │
              │                                                  │
              │  phy_to_imu():                                   │
              │    da[i] = gyro_rad[i] × dt   [rad]  角度增量    │
              │    dv[i] = accel_ms2[i] × dt  [m/s]  速度增量    │
              │                                                  │
              │  ┌─ ins_mw_predict() ─ 1kHz ──────────────────┐  │
              │  │  ins_feed_imu() → Ekf::predict()            │  │
              │  │    ├─ imu_int.addSubSample(da, dv)  多子样   │  │
              │  │    ├─ imu_int.finalize()  圆锥/划桨补偿     │  │
              │  │    ├─ da -= gb×dt, dv -= ab×dt  去零偏     │  │
              │  │    ├─ propagateNominal()  四元数+速度+位置  │  │
              │  │    ├─ computePhi()  误差转移矩阵 15×15      │  │
              │  │    ├─ computeQ()    过程噪声 Q              │  │
              │  │    └─ P = Φ·P·Φᵀ + Q  协方差传播          │  │
              │  └────────────────────────────────────────────┘  │
              │                                                  │
              │  ┌─ ins_mw_vehicle_fuse() ─ 200Hz ───────────┐  │
              │  │  ins_feed_vehicle_constraints()             │  │
              │  │    ├─ still_det.update()  3级静止检测      │  │
              │  │    ├─ accel_noise.update()  动态噪声 EMA   │  │
              │  │    ├─ fuseGravity()  重力矢量→姿态观测     │  │
              │  │    ├─ fuseZeroVelocity()  ZUPT 零速修正    │  │
              │  │    └─ fuseZeroAngularRate()  ZARU 零角速   │  │
              │  └────────────────────────────────────────────┘  │
              │                                                  │
              │  ┌─ ins_mw_gps_fuse() ─ 20Hz ────────────────┐  │
              │  │  t0009_get_pvt() → ins_feed_gps()          │  │
              │  │    ├─ fuseGpsPos()  3D NED 位置融合        │  │
              │  │    ├─ fuseGpsVel()  3D NED 速度融合        │  │
              │  │    └─ fuseGpsYaw()  1D 航向融合 (CoG)      │  │
              │  └────────────────────────────────────────────┘  │
              │                                                  │
              │  ┌─ ins_mw_odom_fuse() ─ 40Hz ───────────────┐  │
              │  │  chassis_get_wheel_odom() → speed_ms       │  │
              │  │  fuseWheelSpeed()  1D 前向速度融合          │  │
              │  └────────────────────────────────────────────┘  │
              │                                                  │
              │  输出: ins_mw_output_t                            │
              │    quat[4], euler[3], vn/ve/vd, pn/pe/pd         │
              │    gyro_bias[3], accel_bias[3]                    │
              │    tilt_accuracy, heading_accuracy, ready         │
              └───────────────────────────────────────────────────┘
```

### 2.3 初始化对准流程 (BLOCKING)

```
ins_mw_init()                              [code/location/ins_middleware.c:79]
  │
  ├─ 1. icm42688_init()                   ICM-42688-P 硬件初始化
  │     SPI, Bank0 寄存器, 250dps/8g/1kHz/LN模式
  │     置 g_imu_ok = true
  │
  ├─ 2. t0009_init()                      T0009 GPS 硬件初始化
  │     UART, UBX协议, NAV-PVT配置
  │     置 g_gps_ok = true/false
  │
  ├─ 3. GPS 原点锁定 + 噪声标定 (~10s 超时)
  │     循环读取 PVT, 质量门控:
  │       fix_type ≥ 3, num_sv ≥ 5, hacc < 50m, vacc < 100m
  │     首个好定位 → 记录 origin_lat/lon/alt
  │     累积 10 个好定位 → 标定噪声基线 gps_pos_xy/z_noise, gps_vel_noise
  │     置 fusion_mask = 0x13 (POS|VEL|YAW)
  │
  ├─ 4. ins_init(&ekf_params)             设置 EKF 参数
  │     → 内部调用 Ekf::reset() 初始化标称状态 + 协方差
  │     → 进入 MODE_INIT → MODE_TILT_ALIGN
  │
  ├─ 5. 静止对准循环 (~5s)
  │     while (!ins_is_aligned()) {
  │       icm42688_read_phy() → phy_to_imu() → ins_try_align()
  │         → Ekf::doTiltAlign():
  │             ├─ ctrl.mode_ctrl.update(dt, gyro_norm)  静止计时器
  │             ├─ bias_capture.addSample()  累加陀螺/加计原始值
  │             ├─ 条件: still_timer ≥ still_time_s && bias_capture.ready()
  │             ├─ getGyroBias()  → nominal.gb   (捕获陀螺零偏)
  │             ├─ getAccelBias() → nominal.ab   (捕获加计零偏)
  │             ├─ getLocalGravity() → local_gravity (实测本地重力)
  │             ├─ mounting.setFromGravity()   IMU→车体安装标定
  │             └─ mode = MODE_NAVIGATION
  │       timeout > 15000ms → ALIGN TIMEOUT
  │     }
  │
  └─ 6. 打印对准报告
        gyro_bias[3], accel_bias[3], euler[3], 采样数
        → 进入导航循环
```

### 2.4 EKF 关键算法细节

#### 2.4.1 预测步骤 ([`ekf.h:169-258`](code/location/ekf_for_mcu/ekf.h#L169-L258))

```
predict(ImuSample):
  1. 多子样累积 (3 个子样)
     - imu_int.addSubSample(da, dv) → 累加圆锥/划桨交叉项
     - imu_sub_target = 3 (标准 3 子样算法)
     - 子样不足时仅累积, 不执行预测

  2. 子样够时 finalize():
     - da_out = Σda + Σ(da_prev × da_cur) / 3    ← 圆锥补偿
     - dv_out = Σdv + Σ(dth×dv + dv×dth) / 6     ← 划桨补偿

  3. 去零偏: da -= nominal.gb × dt, dv -= nominal.ab × dt

  4. propagateNominal(): 四元数指数映射 + 梯形积分
     - q' = q ⊗ exp(da/2)        精确角度增量, 归一化
     - v' = v + R(q)·dv + g·dt   重力加速度 NED (D轴)
     - p' = p + v·dt + ½(R·dv)·dt 梯形位置积分
     参考: [covariance.h:65-130](code/location/ekf_for_mcu/covariance.h#L65-L130)

  5. computePhi(): 15×15 误差状态转移矩阵
     - Φ = I + F·dt (一阶近似)
     - DTH行: I - [da]× (姿态耦合) + [-I·dt] (零偏→姿态)
     - DV行:  [-R·dv]× (加计耦合) + [-R·dt] (零偏→速度)
     - DP行:  I·dt (速度→位置)
     参考: [covariance.h:146-227](code/location/ekf_for_mcu/covariance.h#L146-L227)

  6. computeQ(): 过程噪声
     - Q_att = σ_gyro²·dt · I₃  (旋转噪声)
     - Q_vel = σ_accel²·dt · I₃  (速度噪声)
     - Q_gb  = σ_gb²·dt · I₃     (陀螺零偏随机游走)
     - Q_ab  = σ_ab²·dt · I₃     (加计零偏随机游走)
     参考: [covariance.h:247-297](code/location/ekf_for_mcu/covariance.h#L247-L297)

  7. P = Φ · P · Φᵀ + Q
```

#### 2.4.2 通用融合模板 ([`ekf.h:381-428`](code/location/ekf_for_mcu/ekf.h#L381-L428))

```
fuseInnovation<M>(z, h, H, R, gate):
  1. y = z - h                       创新
  2. S = H·P·Hᵀ + R                  创新协方差
  3. Chi² 门控 (对角近似):  Σ yᵢ²/Sᵢᵢ < gate²
     - GateResult: passed/innovation_norm/consecutive_fails
     - fail_count ≥ max_consecutive_fails → 拒绝融合
  4. K = P·Hᵀ·S⁻¹                    卡尔曼增益
  5. dx = K·y                        误差修正量
  6. P = (I-KH)·P·(I-KH)ᵀ + K·R·Kᵀ   Joseph 形式 (数值稳定)
  7. applyCorrection(dx):            误差注入标称态
     - q = q ⊗ exp(dθ)              四元数 ⊗ 旋转向量 (指数映射)
     - v += dθ, p += dp             线性加法
     - gb += dgb, ab += dab         零偏更新 (均带钳位保护)
```

#### 2.4.3 GPS 位置融合 ([`gps_fusion.h:46-89`](code/location/ekf_for_mcu/gps_fusion.h#L46-L89))

```
fuseGpsPos(ekf, gps):
  观测: z = gpsToNed(lat, lon, alt) → 本地 NED [m]
  预测: h = [pn, pe, pd]ᵀ
  雅可比: H = [0₃ | 0₃ | I₃ | 0₃ | 0₃]  (3×15)
  噪声: R(0,0)=R(1,1)=max(hacc², base_xy²)·k_pdop
        R(2,2)=max(vacc², base_z²)·k_pdop
        k_pdop = max(1.0, pdop/2.0), cap 5.0
  (fuseGpsVel 同理, 观测 vn/ve/vd, H=[0₃ | I₃ | 0₃ | ...])
```

#### 2.4.4 GPS 航向融合 ([`gps_fusion.h:160-201`](code/location/ekf_for_mcu/gps_fusion.h#L160-L201))

```
fuseGpsYaw(ekf, gps):
  条件: speed > min_vel_for_heading (~2m/s), sacc < speed×0.5
  观测: z = atan2(ve, vn)   (GPS 速度方向 → yaw)
  预测: h = eulerYaw(q)
  噪声: σ_yaw = atan2(sacc, speed), clamp [gps_yaw, 0.5 rad]
  雅可比: H = [0, 0, 1 | 0₁₂]  (DTHZ ≈ yaw error, 近水平近似)
```

#### 2.4.5 重力矢量融合 ([`gravity_fusion.h:21-70`](code/location/ekf_for_mcu/gravity_fusion.h#L21-L70))

```
fuseGravity(ekf, accel_body):
  1. 从比力量测 roll/pitch:  roll=atan2(ay, az), pitch=-asin(ax/g)
     保留当前 EKF yaw → 构造观测四元数 q_meas
  2. q_err = q_pred⁻¹ ⊗ q_meas    (四元数差)
  3. 旋转矢量创新: y = 2·[qe_x, qe_y, qe_z]  (小角度近似)
  4. H = [I₃ | 0₃ₓ₁₂]  (直接观测 δθ)
  5. R = (σ_accel/g)² · I₃  (动态噪声, 来自 AccelNoiseEstimator)
```

#### 2.4.6 车辆运动约束 ([`vehicle_constraints.h:40-60`](code/location/ekf_for_mcu/vehicle_constraints.h#L40-L60))

```
applyVehicleConstraints(ekf, accel_body, dt):
  1. still_det.update(gyro_norm, accel_norm, dt):
     level=0 (运动中) → return       不执行任何约束
     level=1 (疑似静止) → 仅重力融合
     level=2 (确认静止, ~0.3s) → 全约束

  2. fuseGravity()                    重力矢量 → 俯仰/滚转观测
  3. fuseZeroVelocity()               ZUPT: 观测 v=0, R=(0.01+0.01·|v|)²
  4. fuseZeroAngularRate()            ZARU: 观测 ω=gyro_raw, h=gb, R=0.0005²
```

#### 2.4.7 轮速计融合 ([`wheel_odom_fusion.h:47-87`](code/location/ekf_for_mcu/wheel_odom_fusion.h#L47-L87))

```
fuseWheelSpeed(ekf, vx_body, noise_ms):
  观测: z = (v_L + v_R) / 2   (编码器计算的前向速度)
  预测: h = R(q)ᵀ的第0行 · v_ned  (机体前向速度)
  雅可比: H(1×15)
    DTHY = -vz, DTHZ = vy         (姿态对投影的影响)
    DVN=R00, DVE=R10, DVD=R20      (速度投影)
  噪声: R = noise_ms²  (来自 bicycle_get_wheel_odom)
```

### 2.5 C-API 接口

所有接口定义在 [`code/location/ekf_for_mcu/ins_c_api.h`](code/location/ekf_for_mcu/ins_c_api.h)。

| 函数 | 用途 | 调用频率 |
|------|------|----------|
| `ins_init(params)` | 初始化滤波器, 进入 INIT→TILT_ALIGN | 上电一次 |
| `ins_try_align(imu)` | 逐步静止对准 | 对准期间每帧 IMU |
| `ins_is_aligned()` | 查询是否完成对准 | 任意 |
| `ins_feed_imu(imu)` | 仅 EKF 预测 (车辆约束已分离) | IMU ODR (1 kHz) |
| `ins_feed_vehicle_constraints()` | 车辆运动约束 (重力+ZUPT+ZARU) | 200 Hz |
| `ins_feed_gps(gps)` | GPS 位置+速度+航向融合 | GPS 频率 (20 Hz) |
| `ins_feed_mag(mag)` | 磁力计航向融合 | 磁力计频率 (20-100 Hz) |
| `ins_feed_wheel_odom(odom)` | 轮速融合 | 40 Hz |
| `ins_get_output(out)` | 获取导航输出 | 任意 |
| `ins_update_params(params)` | 运行时动态更新参数 | 按需 |
| `ins_self_check()` | 滤波器自检 (量纲/协方差) | 诊断 |

**关键数据结构**:

```c
// 输入: IMU 数据 [ins_c_api.h:46-52]
typedef struct {
    uint32_t timestamp_us;
    float    da[3];        // 角度增量 [rad]  机体坐标系
    float    dv[3];        // 速度增量 [m/s]  机体坐标系
    float    dt_angle, dt_velocity;
} ins_imu_data_t;

// 输入: GPS 数据 [ins_c_api.h:55-66]
typedef struct {
    uint32_t timestamp_us;
    double   lat, lon;         float alt_msl;
    float    vel_ned[3];       float hacc, vacc, sacc;
    uint8_t  fix_type;         uint8_t num_sats;
} ins_gps_data_t;

// 输出: 导航状态 [ins_c_api.h:92-123]
typedef struct {
    uint32_t timestamp_us;
    float    quat[4], euler[3];              // 姿态
    float    vn, ve, vd, pn, pe, pd;         // NED 速度+位置
    float    gyro_bias[3], accel_bias[3];    // 在线零偏估计
    float    tilt_accuracy, heading_accuracy; // 1σ 精度
    uint8_t  filter_mode, sensor_health;
    float    gyro_norm, accel_norm;          // 静止检测用
} ins_nav_output_t;

// 参数配置 [ins_c_api.h:129-166]
typedef struct {
    float gyro_noise, accel_noise;           // IMU 噪声 σ
    float gyro_bias_p_noise, accel_bias_p_noise;  // 零偏随机游走
    float gps_pos_xy_noise, gps_pos_z_noise; // GPS 位置噪声
    float gps_vel_noise, gps_yaw_noise;      // GPS 速度/航向噪声
    float wheel_odom_noise;                  // 轮速噪声
    float align_tilt_rad, align_vel, align_pos;  // 初始不确定度
    double origin_lat, origin_lon; float origin_alt; // NED 原点
    uint32_t fusion_mask;                    // 融合掩码 (位域)
    float still_threshold_rad, still_time_s; // 对准参数
} ins_params_t;
```

**融合掩码** (`FusionMask` 枚举, [`estimator_interface.h:135-138`](code/location/ekf_for_mcu/estimator_interface.h#L135-L138)):
| 位 | 值 | 含义 |
|----|----|------|
| 0 | 0x01 | `FUSE_GPS_POS` — GPS 3D 位置 |
| 1 | 0x02 | `FUSE_GPS_VEL` — GPS 3D 速度 |
| 2 | 0x04 | `FUSE_MAG` — 磁力计 3D 矢量 |
| 3 | 0x08 | `FUSE_WHEEL_ODOM` — 轮速计 |
| 4 | 0x10 | `FUSE_GPS_YAW` — GPS 速度航向 |

---

## 3. 底盘控制器设计

### 3.1 控制架构层次

```
control_user (顶层调度)           ← 模式状态机 + ISR 分发
    │
    ▼
control_chassis (底盘协调器)      ← 统一运动接口, 模式路由
    │
    ├── control_bicycle (运动学)   ← Ackermann/Bicycle 逆解+正解+里程计
    │
    ├── control_speed (速度环)     ← 增量式 PID, 2ch (左/右后轮)
    ├── control_steer (舵机环)     ← 位置式 PID, 1ch
    │
    ├── control_path (路径规划)    ← Pure Pursuit + 梯形速度
    │
    ├── control_motor (电机驱动)   ← 3ch PWM 硬件抽象
    └── control_encoder (编码器)   ← 增量(TIM)+绝对(SPI) 传感器抽象
```

### 3.2 应用模式状态机

定义在 [`code/control/control_user.h:47-54`](code/control/control_user.h#L47-L54)：

```c
typedef enum {
    APP_MODE_INIT         = 0,  // 初始化, 等待传感器就绪
    APP_MODE_RAW_REMOTE   = 1,  // 直接 PWM 遥控 (无闭环, 调试用)
    APP_MODE_CLOSE_REMOTE = 2,  // 轮速 + 舵角闭环遥控
    APP_MODE_STATE_REMOTE = 3,  // (v, ω) 自行车模型遥控
    APP_MODE_AUTO         = 4,  // 自主路径跟踪 (Pure Pursuit)
    APP_MODE_FOLLOW       = 5,  // 跟随控制 (保留接口)
} app_mode_t;
```

底盘内部也有对应的模式 ([`control_chassis.h:42-48`](code/control/chassis.h#L42-L48))：

```c
CHASSIS_MODE_DISABLED    = 0,  // E-Stop / 断电
CHASSIS_MODE_DIRECT      = 1,  // 原始 PWM 直通
CHASSIS_MODE_CLOSED_LOOP = 2,  // (轮速, 舵角) PID 闭环
CHASSIS_MODE_VELOCITY    = 3,  // (v, ω) + 逆运动学 + PID
CHASSIS_MODE_AUTO        = 4,  // 路径跟踪
```

### 3.3 控制调度时序

```
┌─── 1 kHz ISR (cc60_pit_ch1_isr) ─────────────────────────────┐
│  sensor_isr()                         [control_user.c:80]     │
│    ├─ ins_mw_predict()                IMU→EKF 预测            │
│    └─ chassis_measure()               编码器→里程计           │
│                                                                 │
│  每 5 次:                                                      │
│    └─ sensor_solution()              200Hz                    │
│         ├─ ins_mw_vehicle_fuse()      stillness+ZUPT+gravity  │
│         ├─ chassis_get_wheel_odom()   获取轮速                 │
│         ├─ ins_mw_odom_fuse()         40Hz EKF 融合            │
│         └─ ins_mw_gps_fuse()         20Hz GPS 融合             │
└────────────────────────────────────────────────────────────────┘

┌─── 250 Hz ISR (cc60_pit_ch0_isr) ────────────────────────────┐
│  control_isr_ctrl()                   [control_user.c:118]     │
│    ├─ remote_task()                   RC→控制量映射           │
│    ├─ Mode dispatch (switch g_app_mode)                        │
│    │    RAW_REMOTE:   chassis_set_duty()                       │
│    │    CLOSE_REMOTE: chassis_set_wheel_targets()              │
│    │    STATE_REMOTE: chassis_set_velocity()                   │
│    │    AUTO:          chassis_load_path() → 自动跟踪          │
│    └─ chassis_control()  ──────────── 核心控制迭代             │
│         ├─ 模式路由: DISABLED/DIRECT/CLOSED_LOOP/VELOCITY/AUTO│
│         ├─ bicycle_inverse(v,ω)  →  轮速+舵角目标              │
│         ├─ speed_update()  ×2    →  增量式 PID (左/右)        │
│         ├─ steer_update()  ×1    →  位置式 PID                │
│         └─ motor_set_all()       →  3ch PWM 输出              │
└────────────────────────────────────────────────────────────────┘

┌─── 主循环 (core0_main while(1)) ──────────────────────────────┐
│  control_loop_telemetry()             遥控+遥测                │
└────────────────────────────────────────────────────────────────┘
```

### 3.4 自行车运动学模型

定义在 [`code/control/control_bicycle.h`](code/control/control_bicycle.h)。

**模型**: 后驱差速 + 前轮平行转向 (非阿克曼)

```
         L (轴距)
    |<----------->|
前轮  ●─────────────●  ← 平行转向, 转角同为 δ
      \           /
       \    ·    /      自行车等效: 单前轮在中心线
        \       /
         ●───●
后轮     | W |           ← 差速驱动

转弯半径:  R = L / tan(δ)
角速度:    ω = v / R = v · tan(δ) / L
```

**逆运动学** (`bicycle_inverse`, 控制指令→执行器):
```
v_l = v - W/2 · ω
v_r = v + W/2 · ω
δ   = atan(ω · L / v)      直行时 (ω≈0) → δ=0
```

**正运动学** (`bicycle_forward`, 轮速→里程计, 中点积分法):
```
v   = (v_L + v_R) / 2
ω   = (v_R - v_L) / W
Δθ  = ω · dt
Δs  = v · dt
Δx  = Δs · cos(θ + Δθ/2)    ← 中点积分 (比欧拉精确)
Δy  = Δs · sin(θ + Δθ/2)
```

**车辆几何参数** ([`control_kconfig.h:87-103`](code/control/kconfig.h#L87-L103)):
| 参数 | 默认值 | 含义 |
|------|--------|------|
| `ACK_WHEELBASE_M` | 0.30m | 轴距 L |
| `ACK_TRACK_WIDTH_M` | 0.20m | 后轮轮距 W |
| `ACK_WHEEL_RADIUS_M` | 0.035m | 有效滚动半径 |
| `ACK_MAX_STEER_ANGLE_RAD` | 0.5236 (~30°) | 转向机械限位 |
| `ACK_MAX_STEER_RATE_RADS` | 3.0 rad/s | 转向速率限制 |
| `ACK_ENC_COUNTS_PER_REV` | 1320 | 编码器分频 (330线×4) |

### 3.5 速度控制器 — 增量式 PID

定义在 [`code/control/control_speed.h`](code/control/control_speed.h)。

```
增量式 PID 公式:
  e[k]  = target - measured
  Δu_p  = Kp · (e[k] - e[k-1])                    比例: 误差变化
  Δu_i  = Ki · e[k] · dt                          积分: 当前误差
  Δu_d  = Kd · (e[k] - 2·e[k-1] + e[k-2]) / dt   微分: 误差加速度
  Δu_ff = ff · (target[k] - target[k-1])          前馈: 目标变化
  Δu    = Δu_p + Δu_i + Δu_d + Δu_ff

  u_raw = u[k-1] + Δu                             增量叠加
  u     = u_prev + clamp(u_raw-u_prev, ±accel_limit·dt)  加速度斜坡
  u     = clamp(u, ±output_limit)                  输出限幅 (duty ticks)
```

**速度 PID 默认参数** ([`control_kconfig.h:109-116`](code/control/kconfig.h#L109-L116)):
| 参数 | 值 | 含义 |
|------|----|------|
| `SPEED_KP_DEFAULT` | 800 | 比例增益 |
| `SPEED_KI_DEFAULT` | 200 | 积分增益 |
| `SPEED_KD_DEFAULT` | 0 | 微分增益 |
| `SPEED_FF_DEFAULT` | 1500 | 前馈增益 (ticks per m/s) |
| `SPEED_INTEG_LIMIT` | 1500 | 积分限幅 |
| `SPEED_OUTPUT_LIMIT` | 5000 | 输出限幅 (±5000 ticks) |
| `SPEED_ACCEL_LIMIT` | 25000 | 加速度斜坡 (ticks/s²) |
| `SPEED_DEADZONE_MS` | 0.01 | 死区 (1 cm/s) |
| `min_output` (默认) | 150 | 最小有效输出 (电机启动阈值) |
| `friction_ff` (默认) | 0 | 摩擦前馈 (克服静摩擦) |

与位置式 PID 的对比优势:
- **无积分累加器**: 天然抗饱和, 输出限幅后自动退饱和
- **软复位** (`speed_reset`): 不清零输出 → 模式切换无冲击
- **硬复位** (`speed_hard_reset`): 清零输出 → 急停时使用

### 3.6 舵机控制器 — 位置式 PID

定义在 [`code/control/control_steer.h`](code/control/control_steer.h)。

```
e = target_deg - measured_deg
u = Kp·e + Ki·∫e·dt + Kd·Δe    位置式 PID
输出: 有符号 duty (电机速度指令), +out=右转, -out=左转
```

**舵机 PID 默认参数** ([`control_kconfig.h:121-128`](code/control/kconfig.h#L121-L128)):
| 参数 | 值 | 含义 |
|------|----|------|
| `STEER_KP_DEFAULT` | 50 | ticks per degree 误差 |
| `STEER_KI_DEFAULT` | 5 | 积分增益 |
| `STEER_KD_DEFAULT` | 0 | 微分增益 |
| `STEER_OUTPUT_LIMIT` | 4000 | 输出限幅 |
| `STEER_INTEG_LIMIT` | 1000 | 积分限幅 |
| `STEER_DEADZONE_DEG` | 0.1° | 误差死区 |
| `STEER_MAX_ANGLE_DEG` | 30° | 机械限位 |

### 3.7 路径规划器 — Pure Pursuit

定义在 [`code/control/control_path.h`](code/control/control_path.h)。

```
Pure Pursuit 算法:
  1. 从 odometry 位姿出发, 在路径上搜索前方 lookahead 距离处的目标点
  2. 计算: 转弯半径 R = L² / (2·cross_track_error)
     角速度 ω = v / R
  3. 速度规划: 梯形速度曲线
     - lookahead = max(lookahead_min, v · lookahead_gain)
     - 接近终点时减速: v_cmd = min(target_speed, sqrt(2·decel·dist))
```

**路径参数** ([`control_kconfig.h:132-138`](code/control/kconfig.h#L132-L138)):
| 参数 | 值 | 含义 |
|------|----|------|
| `PATH_LOOKAHEAD_MIN_M` | 0.5m | 最小前视距离 |
| `PATH_LOOKAHEAD_GAIN_S` | 0.3s | 速度依赖增益 |
| `PATH_MAX_SPEED_MS` | 2.0 m/s | 最大前进速度 |
| `PATH_MAX_ACCEL_MS2` | 1.0 m/s² | 最大加速度 |
| `PATH_MAX_DECEL_MS2` | 1.5 m/s² | 最大减速度 |
| `PATH_MAX_OMEGA_RADS` | 3.0 rad/s | 最大角速度 |
| `PATH_GOAL_TOLERANCE_M` | 0.2m | 航点到达半径 |

### 3.8 电机 PWM 驱动

定义在 [`code/control/control_motor.h`](code/control/control_motor.h)。

**有符号 Duty 约定** (用户侧):
```
duty =    0 → 电机停转  (硬件 PWM = 5000)
duty = +N → 正转 N/5000 (硬件 PWM = 5000 + N)
duty = -N → 反转 N/5000 (硬件 PWM = 5000 - N)
有效范围: ±MOTOR_DRV_OUTMAX = ±5000
```

**三通道映射**:
| 通道 | 引脚 | 功能 |
|------|------|------|
| `MOTOR_CH_LEFT` | ATOM3_CH3 (P00_12), EN=P00_8 | 左后驱动电机 |
| `MOTOR_CH_RIGHT` | ATOM0_CH6 (P02_6), EN=P02_7 | 右后驱动电机 |
| `MOTOR_CH_SERVO` | ATOM2_CH3 (P15_0), EN=P15_1 | 舵机 (380+减速箱) |

**硬件零偏**: `duty_zero = 5000` — 由 `motor_output()` 内部自动叠加, 用户代码不应手动添加。

### 3.9 Chassis API 总结

| 函数 | 用途 |
|------|------|
| `chassis_init(ch, config)` | 初始化整个底盘 (motor+encoder+PID+bicycle+path) |
| `chassis_estop(ch)` | 急停: 禁用电机, 硬复位 PID, 设 DISABLED |
| `chassis_reset(ch)` | 软复位: 清里程计+PID+路径, 保留 PWM 状态 |
| `chassis_set_mode(ch, mode)` | 切换控制模式 |
| `chassis_set_duty(ch, l, r, s)` | DIRECT 模式: 原始 PWM |
| `chassis_set_wheel_targets(ch, speed, steer)` | CLOSED_LOOP 模式: (轮速, 舵角) |
| `chassis_set_velocity(ch, v, omega)` | VELOCITY 模式: (v, ω) 速度指令 |
| `chassis_load_path(ch, points, n, cyclic)` | AUTO 模式: 加载航点 |
| `chassis_measure(ch)` | 传感器采集: 编码器→里程计 (1kHz) |
| `chassis_control(ch)` | 控制迭代: 模式→逆解→PID→PWM (200-250Hz) |
| `chassis_get_state(ch, state)` | 获取遥测快照 |
| `chassis_get_wheel_odom(ch, odom)` | 构建 EKF 轮速计数据 |

### 3.10 PID 通用库

定义在 [`code/control/control_pid.h`](code/control/control_pid.h)。

特性:
- 位置式 PID (被 `control_steer` 使用)
- 积分钳位 (anti-windup)
- 变速积分 (error 依赖性)
- 微分低通滤波 (`deriv_alpha`, 0=off, 0.7~0.9 典型)

---

## 4. Protocol 协议栈

### 4.1 双协议架构

```
UART 字节流
    │
    ▼
protocol_feed_byte(byte)           [code/protocol/protocol_dispatcher.h:61]
    │
    ├── 0xAB → ANO 协议           ← 遥控 + 遥测 (固定帧格式)
    │   ├── ano_unprase()         解析 + 注册通道更新
    │   └── send_ANO_xxx()        打包 + UART 发送
    │
    └── 0xFF → RCP 协议            ← JSON 配置 + 高速二进制数据
        ├── rcp_Receive_Message() 入队
        ├── rcp_task_handler()    JSON 解析 + Category/Tag 分发
        └── protocol_send_rcp()   打包 + UART 发送
```

### 4.2 ANO 协议

定义在 [`code/protocol/ano_send.h`](code/protocol/ano_send.h) + [`code/protocol/ano_receive.h`](code/protocol/ano_receive.h)。

**帧格式**:
```
┌──────┬────────┬────────┬──────┬──────────┬────────┬──────┬──────┐
│ 帧头  │ 本机地址│ 目标地址│ 功能码│ 数据长度  │ 数据内容│ 和校验│ 附加校验│
│ 0xAB │ 0xFD  │ 0x11  │ 1B   │ 2B (LE) │ nB     │ 1B   │ 1B   │
└──────┴────────┴────────┴──────┴──────────┴────────┴──────┴──────┘
```

**发送 API** (车载→上位机):

| 函数 | 功能码 | 数据 |
|------|--------|------|
| `send_ANO_att(pitch, roll, yaw, sta)` | 0x03 | 欧拉角 (deg×100), 状态 |
| `send_ANO_vel(vx, vy, vz)` | 0x07 | NED 速度 (m/s ×100) |
| `send_ANO_posXY(pN, pE)` | 0x08 | 二维位置 (m×100) |
| `send_ANO_pos(pN, pE, pD)` | 0x32 | 三维位置 (m×1000) |
| `send_ANO_imu(acc×3, gyro×3, shock)` | 0x01 | IMU 原始 (int16) |
| `send_ANO_imuf(acc×3, gyro×3, v_odom)` | 0x42 | IMU float (7×float) |
| `send_ANO_gps(fix, sats, lat, lon, h, vel×3, acc×3)` | 0x30 | GPS 定位 |
| `send_ANO_control(c_data[10])` | 0x40 | 遥控通道 (10ch×int16) |
| `send_ANO_height(bar, add, fu, sta)` | 0x05 | 高度 (m×100) |
| `send_ANO_magandtemp(mag×3, temp, sta)` | 0x02 | 磁力计+温度 |

**接收数据结构** (上位机→车载):

```c
// 遥控通道注册表 [ano_receive.h:36-55]
typedef struct {
    int16_t* THR;     // ch0: 油门
    int16_t* YAW;     // ch1: 偏航/转角
    int16_t* SPEED_L; // ch2: 左轮速
    int16_t* SPEED_R; // ch3: 右轮速
    int16_t* STEER;   // ch4: 舵角
    int16_t* VEL;     // ch5: 速度
    int16_t* OMEGA;   // ch6: 角速度
    int16_t* ODOM_X;  // ch7: 里程计 X
    int16_t* ODOM_Y;  // ch8: 里程计 Y
    int16_t* ODOM_THETA; // ch9: 里程计 θ
} Control_administer;
```

**接收 API**:
- `ano_set_control_ch(data, ch_num)` — 注册通道指针 (ch_num 0-9)
- `control_unprase(data)` — 解析遥控帧, 自动更新已注册指针
- `ano_unprase(data, length)` — 帧校验 + 按功能码分发
- `ano_check(data, length)` — Fletcher-8 校验

### 4.3 RCP 协议

定义在 [`code/protocol/rcp_include.h`](code/protocol/rcp_include.h) 及 `rcp_*.h` 系列文件。

**设计模式**: Category → Object → Tag (树形数据结构注册表)

```
Category: "data" | "signal" | "request" | "cmd" | ...
  └── Object: "spd_kp" | "mode_raw" | "gps_origin" | ...
        └── Tag: 实际数据 (bool/float/int32/string/...)
```

**帧格式**:
```
┌──────┬──────────┬──────────┬───────────┐
│ 帧头  │ 长度(2B) │ 类型(1B)  │ 负载      │
│ 0xFF │ BE uint16│ json=0   │ JSON 字符串│
└──────┴──────────┴──────────┴───────────┘
```

JSON 负载结构:
```json
{"CategoryName": "data", "ObjectName": "spd_kp", "value": "800.0"}
```

**核心 API** ([`code/protocol/rcp_user.h`](code/protocol/rcp_user.h)):

| 函数 | 用途 |
|------|------|
| `rcp_init()` | 初始化 RCP 协议栈 (内存池+串口+Category注册) |
| `rcp_administrator_init()` | 初始化 Category/Object 注册表 |
| `rcp_Receive_Message(data, len)` | 接收 JSON 消息入队 |
| `rcp_task_handler()` | 消息队列消费 (JSON 解析+分发) |
| `rcp_unparse(cat, obj)` | 发送 JSON 消息 (查询当前值) |
| `rcp_request_message(cat, obj)` | 发送请求 (向对端请求值) |
| `rcp_unparse_highspeed(data, size)` | 发送高速二进制帧 (imu_frame) |

**内存管理** ([`code/protocol/MemPool.h`](code/protocol/MemPool.h)):
```c
void* rcp_malloc(size_t size);    // 内存池分配
void  rcp_free(void* p);          // 内存池释放
```
- `RCP_MEMORY_STRATEGY=0`: 默认 malloc/free
- `RCP_MEMORY_STRATEGY=2`: 可通过 `rcp_set_memory_hook()` 注入自定义分配器

### 4.4 协议分发中间层

定义在 [`code/protocol/protocol_dispatcher.h`](code/protocol/protocol_dispatcher.h)，统一了 ANO 和 RCP。

```c
// 初始化
void protocol_init(void);

// UART ISR 逐字节喂入 (帧头自动识别 + 路由)
void protocol_feed_byte(uint8_t byte);

// RCP 消息队列处理 (主循环调用)
void protocol_task_handler(void);

// 发送便捷函数
void protocol_send_rcp("data", "spd_kp");       // JSON 配置
void protocol_send_rcp_request("data", "..." );  // 向对端请求
void protocol_send_rcp_highspeed(data, len);     // 高速二进制

// 诊断
void protocol_get_stats(&ano_count, &rcp_count, &bad_count);
```

**UART 端口映射**:
| UART | 用途 | 协议 |
|------|------|------|
| UART0 | 调试串口 | printf / 调试 |
| UART1 | 摄像头 | 专用协议 |
| UART2 | 遥控 | ANO (0xAB 帧头) |
| UART3 | GPS | UBX (0xB5 0x62 帧头) |

### 4.5 ISR 中断系统

所有 ISR 定义在 [`user/isr.c`](user/isr.c)，优先级配置在 [`user/isr_config.h`](user/isr_config.h)。

| 中断 | 触发源 | 优先级 | 服务对象 | 频率 |
|------|--------|--------|----------|------|
| `cc60_pit_ch0_isr` | CCU60_CH0 PIT | 30 | `control_isr_ctrl()` 底盘控制 | 250 Hz |
| `cc60_pit_ch1_isr` | CCU60_CH1 PIT | 31 | `sensor_isr()` 传感器采集+EKF | 1 kHz |
| `cc61_pit_ch0_isr` | CCU61_CH0 PIT | 32 | `pit_1ms_flag++` 系统心跳 | 1 kHz |
| `exti_ch0_ch4_isr` | ERU CH0/CH4 | 40 | IMU INT 回调 (`imu660rc_callback`) | 1 kHz |
| `exti_ch1_ch5_isr` | ERU CH1/CH5 | 41 | ToF 模块回调 | 按需 |
| `exti_ch3_ch7_isr` | ERU CH3/CH7 | 43 | 摄像头 VSYNC 回调 | 30/60 Hz |
| `dma_ch5_isr` | DMA CH5 | 60 | 摄像头 DMA | 行中断 |
| `uart2_rx_isr` | UART2 RX | 17 | `remote_callback()` ANO 遥控 | 115200bps |
| `uart3_rx_isr` | UART3 RX | 20 | GPS UBX (待绑定) | 115200bps |

---

## 5. 数据流与调度时序

### 5.1 系统启动流程

```
CPU0 core0_main():
  ├─ clock_init()               系统时钟 (PLL, SPB, STM)
  ├─ debug_init()               调试串口 UART0
  ├─ control_init()             BLOCKING:
  │    ├─ 延迟 1s
  │    ├─ chassis_init()        电机+编码器+PID+bicycle+path
  │    └─ remote_init()         ANO 遥控接收
  ├─ pit_ms_init(CCU60_CH0, 4)  4ms (250Hz) → control_isr_ctrl
  ├─ pit_ms_init(CCU60_CH1, 1)  1ms (1kHz) → sensor_isr
  ├─ cpu_wait_event_ready()
  └─ while(1): control_loop_telemetry()  ← 20Hz 遥测主循环

CPU1 core1_main():
  ├─ disable_Watchdog()
  ├─ interrupt_global_enable(0)
  ├─ system_start()
  ├─ system_delay_ms(5000)      等待 Core-0 初始化
  ├─ sensor_init()              BLOCKING:
  │    └─ ins_mw_init()         IMU→GPS→EKF 对准 (10-25s)
  ├─ cpu_wait_event_ready()
  └─ while(1): sensor_solution()  ← 200Hz EKF 融合
```

### 5.2 稳态运行时的传感器→控制→执行时序

```
时间轴 →

1ms:  [cc60_ch1 ISR]  sensor_isr()
        ├─ icm42688_read_phy()   IMU 32B 读取 (~20us)
        ├─ ins_mw_predict()      EKF 预测 (多子样累积)
        └─ chassis_measure()     编码器→里程计

        每5ms (counter % 5 == 0):
        └─ sensor_solution() in core1_main while(1)
             ├─ ins_mw_vehicle_fuse()      重力+ZUPT+ZARU
             ├─ ins_mw_odom_fuse()         轮速融合
             └─ [+tick%20==0] ins_mw_gps_fuse()  GPS融合

4ms:  [cc60_ch0 ISR]  control_isr_ctrl()  ← 关键控制帧
        ├─ 读取 nav state
        ├─ remote_task()           RC 通道→控制量
        ├─ switch(g_app_mode)      模式分发
        ├─ chassis_control()
        │    ├─ bicycle_inverse(v,ω) → 轮速+舵角目标
        │    ├─ speed_update()×2   增量式 PID
        │    ├─ steer_update()×1   位置式 PID
        │    └─ motor_set_all()    3ch PWM 输出
        └─ chassis_control() 完成

主循环: control_loop_telemetry()
        ├─ 遥测数据填充
        └─ (可选) send_ANO_xxx() 发送
```

---

## 6. 文件索引

### 6.1 应用层 (`user/`)

| 文件 | 说明 |
|------|------|
| [`user/cpu0_main.c`](user/cpu0_main.c) | Core-0 主函数: 时钟+底盘+遥测 |
| [`user/cpu1_main.c`](user/cpu1_main.c) | Core-1 主函数: 传感器+EKF |
| [`user/isr.c`](user/isr.c) | 全中断服务例程 (15个ISR) |
| [`user/isr_config.h`](user/isr_config.h) | 中断优先级配置 (PIT/UART/EXTI/DMA) |

### 6.2 控制子系统 (`code/control/`)

| 文件 | 说明 |
|------|------|
| [`control_user.*`](code/control/control_user.h) | 顶层应用: `control_init()` / `sensor_init()` / `control_isr_ctrl()` / `control_loop_telemetry()` |
| [`control_chassis.*`](code/control/control_chassis.h) | 底盘协调器: 6种底盘模式 + 传感器采集 + 控制迭代 |
| [`control_bicycle.*`](code/control/control_bicycle.h) | 自行车模型: `bicycle_inverse()` / `bicycle_forward()` / wheel odom |
| [`control_speed.*`](code/control/control_speed.h) | 后轮速度控制器: 增量式 PID + 前馈 + 加速度斜坡 |
| [`control_steer.*`](code/control/control_steer.h) | 舵机位置控制器: 位置式 PID + 死区 + 机械限位 |
| [`control_motor.*`](code/control/control_motor.h) | 三路电机 PWM 驱动: 有符号 duty API |
| [`control_encoder.*`](code/control/control_encoder.h) | 编码器驱动: TIM增量 + SPI绝对 + 滤波 |
| [`control_path.*`](code/control/control_path.h) | 路径规划: Pure Pursuit + 梯形速度曲线 |
| [`control_pid.*`](code/control/control_pid.h) | 通用位置式 PID: anti-windup + 变速积分 + 微分滤波 |
| [`control_remote.*`](code/control/control_remote.h) | 遥控: ANO 接收 + 多模式控制量映射 |
| [`control_fuzzy.*`](code/control/control_fuzzy.h) | 模糊 PID 自整定 |
| [`control_filiter.*`](code/control/control_filiter.h) | 滤波器库 (滑动窗口/低通/卡尔曼) |
| [`control_heading.*`](code/control/control_heading.h) | 航向控制 |
| [`control_common.h`](code/control/control_common.h) | 公共头文件 |
| [`control_include.h`](code/control/control_include.h) | 控制子系统总包含 |
| [`control_kconfig.h`](code/control/control_kconfig.h) | 全部硬件+算法配置常量 |

### 6.3 定位子系统 (`code/location/`)

| 文件 | 说明 |
|------|------|
| [`ins_middleware.*`](code/location/ins_middleware.h) | INS 中间件: IMU/GPS/EKF 统一管理, 单例模式 |
| [`icm42688.*`](code/location/icm42688.h) | ICM-42688-P 驱动: SPI, 250dps/8g/1kHz LN |
| [`t0009_gps.*`](code/location/t0009_gps.h) | T0009 GPS 驱动: UBX-NAV-PVT 解析 |
| [`ekf_for_mcu/estimator_interface.h`](code/location/ekf_for_mcu/estimator_interface.h) | EKF 状态定义+传感器类型+参数+噪声估计器 |
| [`ekf_for_mcu/ekf.h`](code/location/ekf_for_mcu/ekf.h) | EKF 主类: `predict()` / `applyCorrection()` / `fuseInnovation()` / `doTiltAlign()` |
| [`ekf_for_mcu/covariance.h`](code/location/ekf_for_mcu/covariance.h) | 名义状态传播 + Phi 矩阵 (15×15) + Q 噪声矩阵 |
| [`ekf_for_mcu/coning_sculling.h`](code/location/ekf_for_mcu/coning_sculling.h) | 圆锥/划桨 3 子样运动补偿 |
| [`ekf_for_mcu/control.h`](code/location/ekf_for_mcu/control.h) | 创新门控 + 协方差监控 + 传感器健康 + 模式控制器 |
| [`ekf_for_mcu/calib.h`](code/location/ekf_for_mcu/calib.h) | 在线标定管理器 |
| [`ekf_for_mcu/gps_fusion.h`](code/location/ekf_for_mcu/gps_fusion.h) | GPS 位置+速度+航向融合 (3 个函数) |
| [`ekf_for_mcu/gravity_fusion.h`](code/location/ekf_for_mcu/gravity_fusion.h) | 重力矢量→四元数姿态观测融合 |
| [`ekf_for_mcu/vehicle_constraints.h`](code/location/ekf_for_mcu/vehicle_constraints.h) | ZUPT + ZARU + 静止检测 + 重力约束 |
| [`ekf_for_mcu/wheel_odom_fusion.h`](code/location/ekf_for_mcu/wheel_odom_fusion.h) | 轮速 1D 前向速度融合 (自行车模型) |
| [`ekf_for_mcu/mag_fusion.h`](code/location/ekf_for_mcu/mag_fusion.h) | 磁力计 3D 矢量融合 |
| [`ekf_for_mcu/gps_control.h`](code/location/ekf_for_mcu/gps_control.h) | GPS 质量分级 / PDOP 缩放 / 速度航向门控 |
| [`ekf_for_mcu/mag_control.h`](code/location/ekf_for_mcu/mag_control.h) | 磁力计倾斜门控 |
| [`ekf_for_mcu/ins_c_api.*`](code/location/ekf_for_mcu/ins_c_api.h) | C API 封装 (C++ → C 桥接) |
| [`matrix_for_mcu/`](code/location/matrix_for_mcu/) | 嵌入式矩阵库: Matrix/Vector/Quaternion/Dcm/Euler |

### 6.4 协议子系统 (`code/protocol/`)

| 文件 | 说明 |
|------|------|
| [`protocol_dispatcher.*`](code/protocol/protocol_dispatcher.h) | 协议分发: 帧头识别 (0xAB/0xFF) + 双协议路由 |
| [`ano_send.*`](code/protocol/ano_send.h) | ANO 发送: 14 种功能码, 帧打包+UART |
| [`ano_receive.*`](code/protocol/ano_receive.h) | ANO 接收: 遥控帧解析 + 通道指针注册表 |
| [`rcp_message.*`](code/protocol/rcp_message.h) | RCP 消息队列 |
| [`rcp_Category.*`](code/protocol/rcp_Category.h) | RCP Category 注册表 |
| [`rcp_Tag.*`](code/protocol/rcp_Tag.h) | RCP Tag 数据类型 |
| [`rcp_type.h`](code/protocol/rcp_type.h) | RCP 类型定义 |
| [`rcp_user.*`](code/protocol/rcp_user.h) | RCP 用户层: `rcp_init()` / `rcp_unparse()` / 串口帧打包 |
| [`rcp_include.h`](code/protocol/rcp_include.h) | RCP 总包含 |
| [`rcp_error.h`](code/protocol/rcp_error.h) | RCP 错误码 |
| [`cJSON.*`](code/protocol/cJSON.h) | 轻量 JSON 解析/生成库 |
| [`MemPool.*`](code/protocol/MemPool.h) | 内存池 |

---

## 7. 任务进度

### 已完成任务

初步跑通控制、定位和通信三部分系统；

### 仍需完成任务

- 通过配置遥控，完整监控/控制整车的各个状态。

- 检查定位模块是否存在计算错误或其他漏洞，指出并修复BUG，同时确保定位精度（cm/dm级）和稳定性

- 给出路径规划方案和实现，要求能实现采集遥控路径、跟踪路径、绕行锥桶、倒车入库等任务，并且方便控制

- 修复文档乱码，将所有.c/.h文件编码格式调整为utf-8,添加必要注释说明

## 附录 A: 关键配置参数速查

### A.1 EKF 噪声参数 (ICM-42688-P 标定)

| 参数 | 默认值 | 来源 |
|------|--------|------|
| `gyro_noise` | 1.5e-3 rad/s | 2.8 mdps/√Hz ARW × 1.7 |
| `accel_noise` | 3.5e-2 m/s² | 70 µg/√Hz VRW × 3.0 |
| `gyro_bias_p_noise` | 1.0e-3 rad/s/√s | bias instability × 3.0 |
| `accel_bias_p_noise` | 3.0e-4 m/s²/√s | — |
| `gps_pos_xy_noise` | 1.5 m | u-blox 标称 (可被标定覆盖) |
| `gps_pos_z_noise` | 3.0 m | u-blox 标称 (可被标定覆盖) |
| `gps_vel_noise` | 0.3 m/s | u-blox 标称 (可被标定覆盖) |
| `gps_yaw_noise` | 0.08 rad | 航向观测噪声基线 |
| `wheel_odom_noise` | 0.05 m/s | 编码器噪声基线 |
| `align_tilt_rad` | 0.05 rad | 初始倾斜不确定度 |
| `align_vel` | 0.5 m/s | 初始速度不确定度 |
| `still_threshold_rad` | 0.02 rad/s | 静止判定陀螺阈值 |
| `still_time_s` | 5.0 s | 静止对准时长 |

### A.2 控制回路速率

| 任务 | 频率 | ISR/源 | 位置 |
|------|------|--------|------|
| IMU 采集 + EKF 预测 | 1 kHz | cc60_pit_ch1 | [isr.c:27](user/isr.c#L27) |
| 底盘控制 (sensor side) | 200 Hz | sensor_tick % 5 | [control_user.c:93](code/control/control_user.c#L93) |
| 底盘控制 (actuator side) | 250 Hz | cc60_pit_ch0 | [isr.c:16](user/isr.c#L16) |
| 车辆约束融合 | 200 Hz | sensor_tick % 5 | [control_user.c:96](code/control/control_user.c#L96) |
| GPS 融合 | 20 Hz | sensor_tick % 20 | [control_user.c:107](code/control/control_user.c#L107) |
| 轮速计融合 | 40 Hz | 每次 sensor_solution | [control_user.c:103](code/control/control_user.c#L103) |
| 遥测循环 | ~20 Hz | core0_main while(1) | [cpu0_main.c:40](user/cpu0_main.c#L40) |

### A.3 控制回路默认增益

| 控制器 | Kp | Ki | Kd | 输出限幅 |
|--------|----|----|----|---------|
| 速度 PID (实际) | 5000 | 2000 | 0 | ±2000 |
| 速度 PID (kconfig 默认) | 800 | 200 | 0 | ±5000 |
| 舵机 PID (实际) | 300 | 0 | 0 | ±4000 |
| 舵机 PID (kconfig 默认) | 50 | 5 | 0 | ±4000 |
| 前馈 | 1500 (speed) / 0 (steer) | — | — | — |

---

## 附录 B: 硬件引脚分配

| 功能 | 引脚 | 外设 |
|------|------|------|
| 左电机 PWM | P00_12 | ATOM3_CH3 |
| 左电机 EN | P00_8 | GPIO |
| 右电机 PWM | P02_6 | ATOM0_CH6 |
| 右电机 EN | P02_7 | GPIO |
| 舵机 PWM | P15_0 | ATOM2_CH3 |
| 舵机 EN | P15_1 | GPIO |
| 左编码器 CH1 | P02_8 | TIM4 |
| 左编码器 CH2 | P00_9 | TIM4 |
| 右编码器 CH1 | P10_3 | TIM5 |
| 右编码器 CH2 | P10_1 | TIM5 |
| 舵机编码器 MOSI | P20_14 | SPI0 |
| 舵机编码器 MISO | P20_12 | SPI0 |
| 舵机编码器 SCLK | P20_11 | SPI0 |
| 舵机编码器 CS | P20_9 | GPIO |
| ICM-42688 CS | P20_13 | SPI0 (共享) |
| IMU INT | P15_4 | ERU_CH0 |
| ToF INT | P14_3 | ERU_CH1 |
| 摄像头 VSYNC | P02_0 | ERU_CH3 |
| 摄像头 PCLK | P00_4 | ERU_CH2 |
| UART0 (调试) | — | ASCLIN0 |
| UART1 (摄像头) | — | ASCLIN1 |
| UART2 (遥控) | — | ASCLIN2 |
| UART3 (GPS) | — | ASCLIN3 |
