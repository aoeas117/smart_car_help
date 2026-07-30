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

## 待处理 (Known Issues)

### KI-001: GPS PDOP 字段未从 u-blox 模块读取
[ins_c_api.cpp:406](code/location/ekf_for_mcu/ins_c_api.cpp#L406) — `s.data.pdop = 2.0f` 硬编码。

### KI-002: 纯 IMU 对准无绝对航向观测
[ekf.h:508](code/location/ekf_for_mcu/ekf.h#L508) — `nominal.q = Quat()` 恒设 yaw=0。只有重力观测，yaw 不可观测。需 GPS/磁力计 或手动指定初始航向。

---

## 变更统计

| 日期 | 新增修复 | 🔴严重 | 🟡中等 | 🟢低 |
|------|---------|--------|--------|------|
| 2026-07-31 R1 | 5 | 1 | 1 | 2 |
| 2026-07-31 R2 | 2 | 1 | 1 | 0 |
| **合计** | **7** | **2** | **2** | **2** |
