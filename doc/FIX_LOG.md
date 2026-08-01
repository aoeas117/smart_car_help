# 代码修复日志 (Fix Log)

> 记录 `code/location/` 及 EKF 子模块的所有修复，按时间倒序。

---

## 2026-07-31 — 第二轮修复

### FIX-006: propagateNominal() 位置梯形积分顺序错误 — 使用 v_new 代替 v_old

**文件:** [covariance.h](code/location/ekf_for_mcu/covariance.h#L117-L132)  
**严重度:** 🟡 中等（量级偏差，每帧多积 dv·dt，加速度 1m/s² 时约 0.002m/s² 的位置漂移）  
**修复时间:** 2026-07-31

**问题描述:**
原代码先更新速度 `s.v += dv_n`，然后位置积分 `s.p += s.v*dt + 0.5*dv_n*dt`。此时 `s.v` 已是 v_new，导致：
```
p += (v_old + dv)*dt + 0.5*dv*dt = v_old*dt + 1.5*dv*dt
```
正确梯形积分应为 `v_old*dt + 0.5*dv*dt` → 多积了 `dv*dt`。

**修复方案:**
位置更新移到速度更新**之前**，直接用 v_old：
```
p += s.v*dt + 0.5*dv_ned*dt     ← s.v 还是 v_old
v += dv_ned                      ← 最后更新速度
```

### FIX-007: 确认 setFromGravity 重力方向取反 — 适配 Z-down IMU

**文件:** [ekf.h](code/location/ekf_for_mcu/ekf.h#L499-L504)  
**严重度:** 🔴 严重（修复前 mounting 产生 180° roll，导致重力融合持续误修正）  
**修复人:** 用户  
**修复时间:** 2026-07-31

**问题描述:**
`getGravityDir()` 返回加速度计均值（比力 = 指向天空）。Z-down IMU 静止时 `accel_mean ≈ [0, 0, -g]`。`setFromGravity()` 使用标准公式 `roll=atan2(gy,gz)`，要求 `gz>0`。传入未取反的 `[0,0,-g]` 时 `roll=π`（180°），mounting 旋转把所有后续 IMU 数据翻转 Y/Z，导致：
- 重力融合观测到"上下颠倒"的加速度 → 持续向 180° roll 修正 nominal.q
- 零偏去偏后符号错误 → 加计积分被污染
- 最终表现为 x 轴加速度积分方向反转

**修复方案:**
取反后传入：`g_imu = {-grav[0], -grav[1], -grav[2]}`，将指向天空的比力转为指向地心的重力方向。Z-down 水平 IMU 静止时：`g_imu = [0, 0, +g]` → `roll = atan2(0, +g) = 0` → mounting 恒等变换。

---

## 2026-07-31 — 第一轮修复

### FIX-001: fuseGpsYaw() 航向角 ±π 环绕缺失

**文件:** [gps_fusion.h](code/location/ekf_for_mcu/gps_fusion.h#L175-L238)  
**严重度:** 🔴 严重  
**修复时间:** 2026-07-31

**问题:** 航向越过 ±180° 时创新 `y = z - h` 变为 ~±2π (6.28 rad)，远超卡方门控阈值，yaw 融合静默失效。  
**修复:** 手动 wrap 创新到 [-π, π]，展开 fuseInnovation 手动步骤以避免模板重算未环绕的创新。

### FIX-002: ImuIntegrator 未使用的 prev_delta_ang / prev_delta_vel

**文件:** [coning_sculling.h](code/location/ekf_for_mcu/coning_sculling.h#L38-L39)  
**严重度:** 🟢 低  
**修复时间:** 2026-07-31

**修复:** 删除两个从未被读取的字段及赋值代码。

### FIX-003: ins_mw_print() 标量伪装为 3D 向量

**文件:** [ins_middleware.c](code/location/ins_middleware.c#L627-L629)  
**严重度:** 🟢 低  
**修复时间:** 2026-07-31

**修复:** 改为 `gyro_norm=%.4f rad/s  accel_norm=%.2f m/s^2`。

### FIX-004: nav_location.c/h → DEPRECATED

**文件:** [nav_location.h](code/location/nav_location.h#L1)  
**严重度:** 🟡 中等  
**修复时间:** 2026-07-31

**说明:** 与 `ins_middleware` 功能重复但有多个已知缺陷（dt 硬编码、无轴重映射、无 GPS 降级、对准超时依赖编译器优化）。

### FIX-005: 测试历程目录建立

**文件:** `test/test_00~04_*.c`  
**创建时间:** 2026-07-31

5 个测试文件，每个包含 `core1_main` / `ISR` / `core0_main` 三部分。

---

## 2026-08-01 — ENU→NED 坐标系统一迁移

### MIG-001: 全局坐标系从 ENU 迁移到 NED

**涉及文件:** `control_bicycle.c/h`, `control_path.c/h`, `control_user.c/h`, `control_park.c/h`, `control_chassis.h`, `control_remote.c`  
**严重度:** 🟡 中等（符号翻转 + 坐标轴交换，纯内部约定变更，不影响外部接口协议）  
**迁移时间:** 2026-08-01

**背景:** EKF 内部使用 NED (北-东-地)，但 `nav_pose_publish()` 将其转换为 ENU 再发布。自行车模型里程计也用 ENU 约定。两套坐标系并存增加维护负担。

**变更内容:**

| 模块 | 变更 |
|------|------|
| `nav_pose_publish()` | 移除 π/2−yaw 转换，NED 直出: x=pn, y=pe, θ=yaw |
| `bicycle_forward()` | ω 符号: `(vl−vr)/W` (CW+), fwd/left 基底向量匹配 NED yaw |
| `bicycle_inverse()` | 轮速公式: `v_L=v+W/2·ω, v_R=v−W/2·ω` (ω>0=CW=右转) |
| `path_update()` | ω 输出取反: `omega_ned = -omega_geo` |
| `park_generate()` | NED yaw 入口→内部 CCW 角转换, th1 公式修正 |
| `park_predict_final_pose()` | th 计算: `theta0 + sigma*PI/2` |
| `kTestPath` | 坐标改为 NED: x=北, y=东 |

**ω 符号约定 (NED):** ω>0 = CW (右转) = 左轮快、右轮慢。与 NED yaw (北=0, CW+) 一致。

---

## 待处理 (Known Issues)

### KI-001: GPS PDOP 字段未从 u-blox 模块读取
[ins_c_api.cpp:406](code/location/ekf_for_mcu/ins_c_api.cpp#L406) — `s.data.pdop = 2.0f` 硬编码。

### KI-002: 纯 IMU 对准无绝对航向观测
[ekf.h:508](code/location/ekf_for_mcu/ekf.h#L508) — `nominal.q = Quat()` 恒设 yaw=0。只有重力观测，yaw 不可观测。需 GPS/磁力计 或手动指定初始航向。

### KI-003: location 复位后 waypoint[0] 被瞬间跳过导致路径跟踪方向错误

**涉及文件:** [control_path.c](code/control/control_path.c#L81-L130), [control_user.c](code/control/control_user.c#L156-L161)  
**严重度:** 🟡 中等（仅在 `location` 复位后路径首点与车辆位姿重合时触发）  
**发现时间:** 2026-08-01

**问题描述:**

`kTestPath` 的 waypoint[0] 位于 `(0, 0)`。`location` 指令将当前 EKF 位姿复位为 `(0, 0, ~0)`，与 waypoint[0] 完全重合。`path_update()` 每拍第一步是航点推进：

```c
waypoint_passed() → 距离 0 < goal_tolerance(0.2m) → 立刻通过
path.current: 0 → 1
```

随后 `lookahead_point()` 从 `current=1` 开始往前搜索前视圆交点。段 1→2 `(5,0)→(5,-5)` 距车 5m，前视圆 (r=0.5m) 够不着。最终命中段 3→4 `(0,-5)→(0,0)` 在 `(0, -0.5)` 处，前视点指向**南方**。而路径期望车辆从 (0,0) 往**东** (5,0) 行驶。

**结果:** 车辆向南启动 → 横向偏差迅速超限 → 失控。

**为什么没有 location 时正常:** EKF 绝对坐标不在 (0,0)，waypoint[0] 不会立即通过，车辆正常向 (0,0) 追踪，到达后平滑推进到 waypoint[1]。

**修复方案 (待实施):**

1. **`lookahead_point()` 增加前一段搜索** [control_path.c:92-130](code/control/control_path.c#L92-L130)：在主循环前先检查 segment `(current-1 → current)`。这样即使 current 已跳过 waypoint[0]，前视圆仍能命中 `(0,0)→(5,0)` 段，找到正确的前视点 `(0.5, 0)`。

2. **`rcp_location` 调用 `path_restart()`**：新增 API 将 `path.current` 重置为 0、`path_complete` 重置为 false，防止之前路径已跑完导致 AUTO 输出零速。

---

## 变更统计

| 日期 | 新增修复 | 🔴严重 | 🟡中等 | 🟢低 |
|------|---------|--------|--------|------|
| 2026-07-31 R1 | 5 | 1 | 1 | 2 |
| 2026-07-31 R2 | 2 | 1 | 1 | 0 |
| **合计** | **7** | **2** | **2** | **2** |
