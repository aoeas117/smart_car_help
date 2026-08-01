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
| ~~`path_update()`~~ | ~~ω 输出取反: `omega_ned = -omega_geo`~~ ❌ **这条是错的，已被 MIG-002 撤销** |
| ~~`park_generate()`~~ | ~~NED yaw 入口→内部 CCW 角转换~~ ❌ **这条是错的，已被 MIG-002 撤销** |
| `park_predict_final_pose()` | th 计算: `theta0 + sigma*PI/2` ✅ 正确 |
| `kTestPath` | 坐标改为 NED: x=北, y=东 ✅ 正确 |

> ⚠️ 上表中划掉的两条是 MIG-001 的**误改**：把"ENU→NED"理解成需要额外做一次
> 坐标变换/取反，而实际上不需要（见 MIG-002 的推导）。请勿照此表再次施加。

**ω 符号约定 (NED):** ω>0 = CW (右转) = 左轮快、右轮慢。与 NED yaw (北=0, CW+) 一致。

### MIG-002: 修正 MIG-001 遗留的 3 处坐标变换错误

**涉及文件:** `control_path.c`, `control_park.c`
**严重度:** 🔴 严重（转向反打 = 正反馈发散；左右库位对调）
**修复时间:** 2026-08-01
**依据:** 台账 5.1 / 5.3 的实车反馈

**迁移的症结（先说清楚，否则每一处都会重复踩）:**

NED 水平面取 (x=北, y=东)、yaw 从北量向东时：

```
fwd  = ( cosθ,  sinθ)          θ=0→北 ✓   θ=90°→东 ✓
left = ( sinθ, −cosθ)          (ENU 是 (−sinθ, cosθ))
转 φ 的矩阵 = [[cosφ,−sinφ],[sinφ,cosφ]]        ← 标准矩阵
```

这套 NED 约定与"标准数学系 (x,y) + CCW 正"在**代数上完全等价**，只是轴换了名字。
所以所有"几何"代码（atan2 求方位角、κ=2sinα/Ld、ω=v·κ、绕点旋转、线段求交）
**一个符号都不需要改**。

真正随坐标系变的只有 ω>0 的**物理含义**：ENU 左转 → NED 右转。
所以唯一需要翻符号的是"ω 接到轮子上"那一层，即 `bicycle_forward` 的
`ω=(v_L−v_R)/W` 和 `bicycle_inverse` 的 `v_L,R = v ± W/2·ω`
—— MIG-001 把这两处翻对了，**本次未动**。

MIG-001 的 3 处错误都源于"想额外再做一次 ENU↔NED 转换"，而那次转换是多余的：

| # | 位置 | 错误 | 后果 |
|---|------|------|------|
| a | `path_update()` | `omega_cmd = -omega_geo`（"几何 CCW → NED CW"） | **重复取反 → 转向反打**。实车：车在路径左侧却往左打舵。闭环仿真方形路径发散 6.125 m |
| b | `park_generate()` | `fwd=(cosθ,−sinθ)`, `left=(sinθ,cosθ)`（"θ 取反当 CCW 角"） | 等价于平面镜像 → **左右后方库位对调**（要求 park_r 生成的是左后方路径） |
| c | `park_generate()` | `dtheta_total = −σ·π/2`，与 `park_predict_final_pose()` 的 `+σ·π/2` 相反 | 路径末点与解析解不是同一个点 |

**c 的正确符号依据:** 倒车入右后方库位时车尾甩向右，车头因此向左摆，从上方看是
逆时针；NED yaw 顺时针为正，所以 yaw 减小。右后方 σ=−1 → Δθ = −90° ✓

**主机验证 (47 项断言全过):**

| 项 | 修复前 | 修复后 |
|---|---|---|
| 车在路径左侧的 ω / 舵角 | −0.992 / −49.5° (往左打) | +0.992 / +49.5° (往右打) |
| 方形路径稳态偏离 | 6.125 m (发散) | 0.154 m |
| 右后方库位末点 | (北1.146, 东−0.701) ← 实为左后方的值 | (北1.146, 东−0.804) = 解析解 |
| 倒车入库闭环 | 位置误差 8.36 m，未跑完 | 4.29 s 倒进库位，误差 0.024 m / 7.8° |

> 验证程序 `test_ned.c` 放在会话 scratchpad，**未入库** —— `test/` 目录已被
> 3c9ffbc 刻意删除并从 `.cproject` 排除列表移除，本次尊重该决定。

---

## 2026-08-01 — IMU 量程调整

### CFG-001: 陀螺量程 ±250 → ±500 dps（加计维持 ±8 g）

**文件:** [ins_middleware.c](code/location/ins_middleware.c#L142)
**严重度:** 🟡 中等（提高抗饱和余量，避免不可恢复的姿态误差）
**修改时间:** 2026-08-01

**改动:** 一行 —— `.gyro_fs = ICM42688_GYRO_FS_250` → `ICM42688_GYRO_FS_500`。
加计原本**已经是** `ICM42688_ACCEL_FS_8`（±8 g），未改动。
同步更新了启动 printf 和 `ins_middleware.h` 的头注释里的 "250dps/8g" 字样。

**为什么要放大陀螺量程:**

路径跟踪的角速度上限 `PATH_MAX_OMEGA_RADS = 3.0 rad/s = 172 dps`，±250 只剩
**1.45 倍余量**。倒车入库贴着机械限位转、压到坎、或轮子打滑时的瞬时角速度很容易
冲过 250 dps。陀螺一旦饱和，那一段的角增量就是错的 —— 而饱和不像噪声，不会被
EKF 平均掉，会在姿态里留下**不可恢复**的偏差。±500 给到 2.9 倍余量。

**代价可以忽略，不需要重标定 `gyro_noise`:**

| 量程 | LSB | 量化噪声 σ = LSB/√12 |
|---|---|---|
| ±250 dps | 250/32768 = 1.33e-4 rad/s | 3.8e-5 rad/s |
| ±500 dps | 2.66e-4 rad/s | 7.7e-5 rad/s |

配置的 `gyro_noise = 1.5e-3 rad/s` 由 ARW 和 LPF 带宽决定，**与量程无关**。
二者正交合成：√(1.5e-3² + 7.7e-5²) ≈ 1.502e-3 —— 只涨 **0.13%**，无需改动。
静止检测门限 `still_det.gyro_threshold = 0.03 rad/s`（[ekf.h:126](code/location/ekf_for_mcu/ekf.h#L126)）
也远大于量化噪声，同样不用动。

**加计为什么维持 ±8 g:** 地面车正常 <1 g，±8 g 已覆盖过坎冲击。再放大只会白扔
分辨率，而加计分辨率直接影响重力对准的俯仰/横滚精度。

**换算链已确认是自动的:** `icm42688_init()` 按 `.gyro_fs` 查表算出
`dev->gyro_scale_rad`（[icm42688.c:359-363](code/location/icm42688.c#L359-L363)），
`raw_to_phy()` 用的就是它，全工程没有任何写死 250 的地方。

**寄存器写入路径已确认有效**（这一点必须查，否则改了结构体但硬件没变）:
`GYRO_CONFIG0 = (gyro_fs & 3) << 5 | (odr & 0xF)`，带读回校验循环
（[icm42688.c:321-329](code/location/icm42688.c#L321-L329)）。
枚举映射与数据手册一致：`GYRO_FS_SEL = 010 → ±500 dps`（`FS_500 = 0x02` ✓）。

> 注意这与"低通滤波带宽疑似写错寄存器"（`claude修改说明.txt` 第 54 项：
> `GYRO_ACCEL_CONFIG0`(0x52) 从未被写入，驱动写的是 `*_CONFIG1` 的 [7:5]）
> **是两条独立的寄存器路径**：量程在 `GYRO_CONFIG0`(0x4F) / `ACCEL_CONFIG0`(0x50)，
> 所以本次改动生效与否不受第 54 项影响。第 54 项仍未修。

**尚未上板。** 上板清单见 `claude修改说明.txt` 第四部分 **8.6 节**。
关键确认点：启动串口打印 `500dps/8g` 只证明配置下去了，不证明寄存器生效 ——
真正的判据是对准报告里的 `gyro_bias` 量级应与 ±250 时代相当（量程只改分辨率，
不改变零偏本身；若量级差一倍，说明 scale 没跟着变）。

---

## 2026-08-01 — 路径跟踪: 航点被成片提前判"已通过"

### FIX-008: waypoint_passed() 过线判据取了"出边"而非"入边"

**文件:** [control_path.c](code/control/control_path.c#L194)
**严重度:** 🔴 严重（非循环路径下车原地停死；循环路径下 progress 乱跳、轨迹乱走）
**修复时间:** 2026-08-01
**依据:** 实车反馈"走不完一条直线小车就会停止"，`prog = 50%`，`Mission: IDLE`

**问题描述:**

`waypoint_passed()` 的"越过切向垂线"判据，切向取的是**出边**（本点 → 下一点）：

```c
if (idx + 1 < p->count) {          /* ← 出边, 错 */
    tx = p->points[idx + 1].x - wp->x;
    ty = p->points[idx + 1].y - wp->y;
}
...
return (dx * tx + dy * ty) > 0.0f;
```

在**拐角**处，出边指向的是下一条边的方向，于是这个点积量的是完全错误的轴。

以 `kTestPath` 为例，`waypoint[1] = (北5, 东0)`，它的出边指向正东（去 `(5,5)`）：

```
dot = (车 − waypoint[1]) · (0, 5) = 车的东向偏差 × 5
```

**完全不看车在北向上还差 4.5 m**。车只要有 1 cm 的东向偏差就判"已通过" ——
而实车 EKF 位姿的横向噪声远大于 1 cm。

**复现（主机仿真，位姿噪声 σ=1 cm）:**

| | 修复前 | 修复后 |
|---|---|---|
| 循环路径 (`cyclic=true`) | t=1 s 车在北 0.375 m，`cur` 已从 0 跳到 **5**（prog 83%）；随后随噪声正负在 5→3→2 之间**倒退**，途中正好经过 **prog=50%** | `cur` 0→1 后在整条 5 m 直线上稳定不动，过了真实拐角才进 2。progress 单调 |
| 非循环路径 (`cyclic=false`) | **t=1 s 车停死在北 0.216 m**，`cur=6`、`prog=100%`、`path_complete=1`（闩锁，不可恢复） | 16 s 内正常跑完直线并过拐角，无早停 |

非循环那一列就是反馈的现象：`current` 被噪声一路 march 到 `count`，
`path_complete` 置位并**闩锁**，AUTO 分支从此恒输出零速 —— 车"走不完一条直线就停"。
`prog=50%` 则是循环路径下 `current` 在错误值之间跳动时的某一瞬间读数
（progress = current/count，与车的实际位置已经完全脱钩）。

**修复方案:** 切向改取**入边**（上一点 → 本点）：

```c
if (idx > 0) {                      /* 入边 */
    tx = wp->x - p->points[idx - 1].x;
    ty = wp->y - p->points[idx - 1].y;
} else if (p->cyclic && p->count > 1) {
    tx = wp->x - p->points[p->count - 1].x;   /* 循环: 首点入边来自末点 */
    ...
} else if (p->count > 1) {
    tx = p->points[1].x - wp->x;              /* 非循环首点无入边, 只能用出边 */
    ...
}
```

判据于是变成"车在**接近这个点的那个方向**上是否已经越过它"，这才是"通过航点"
的物理含义。`waypoint[1]` 的入边 = 正北 → 车必须真的开过北 5 m 才算通过。

**为什么原本引入过线判据的目的仍然满足:** 当初加它是为了解决"切弯时车从内侧
抄过去、进不了到达半径、卡在同一个航点上打转"。车从内侧抄过拐角时，同样会越过
"入边在该点处的垂线"，而且触发得比用出边**更早更稳**。

**回归:** NED 全套 47 项 + 任务状态机 55 项断言全过（后者从 913699e 取回运行）。

**尚未上板。** 上板清单见 `claude修改说明.txt` 第四部分 **8.3 节**。

---

## 待处理 (Known Issues)

### KI-001: GPS PDOP 字段未从 u-blox 模块读取
[ins_c_api.cpp:406](code/location/ekf_for_mcu/ins_c_api.cpp#L406) — `s.data.pdop = 2.0f` 硬编码。

### KI-002: 纯 IMU 对准无绝对航向观测
[ekf.h:508](code/location/ekf_for_mcu/ekf.h#L508) — `nominal.q = Quat()` 恒设 yaw=0。只有重力观测，yaw 不可观测。需 GPS/磁力计 或手动指定初始航向。

### ~~KI-003~~ ✅ 已修复 (2026-08-01) — location 复位后 waypoint[0] 被瞬间跳过导致路径跟踪方向错误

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

**修复方案:** ✅ **已实施 (2026-08-01)**

1. ✅ **`lookahead_point()` 扫描起点提前一段** — 从 `(current-1 → current)` 开始而不是从 `current`，扫描段数 `n → n+1`。循环路径下 `current==0` 时回绕到末段；非循环则留在首段。

   不会把车往回拽：车辆已真正走过 `(current-1)` 那一段时，前视圆通常与它不相交（圆心已经过去了）；即使相交，取的也是较大根（段上更靠前的交点），方向仍沿路径前进。

2. ✅ **新增 `path_restart()`，`rcp_location` 调用它** — 归零 `path.current`、清 `path_complete`、清速度斜坡，但不重新 `path_load`（航点数组和 `cyclic` 保持原样）。若当前是 `PATH_MODE_DIRECT`（被 `path_clear` 切回去过）则恢复 `PURSUIT`，否则 restart 之后 AUTO 仍然只透传恒为 0 的 `direct_v/omega`。

   只改了 `location` 信号的**行为**，没有改协议（信号名、帧格式、注册表都没动）。

**主机验证:** 首点与车辆位姿重合的路径 —
修复前 6s 后车跑到 (北 0.21, 东 2.81) yaw 95°，往**东**冲了；
修复后 (北 3.00, 东 0.00) yaw 0°，正确沿路径往北。

> 维护者已用"把首点偏东 0.3m"（`control_user.c` 的 `kTestPath`）绕开了这个问题。
> 那个绕法有效但脆弱：它只保证**那一条**路径不重合。录制回放的路径首点就在车
> 当前位置附近，一样会踩到。所以根因仍然修掉了，两者不冲突。

---

## 变更统计

| 日期 | 新增修复 | 🔴严重 | 🟡中等 | 🟢低 |
|------|---------|--------|--------|------|
| 2026-07-31 R1 | 5 | 1 | 1 | 2 |
| 2026-07-31 R2 | 2 | 1 | 1 | 0 |
| 2026-08-01 MIG | 1 (MIG-001 迁移) | 0 | 1 | 0 |
| 2026-08-01 MIG-002 | 3 (迁移遗留) | 2 | 1 | 0 |
| 2026-08-01 KI-003 | 2 (lookahead + path_restart) | 0 | 2 | 0 |
| 2026-08-01 CFG-001 | 1 (陀螺量程) | 0 | 1 | 0 |
| 2026-08-01 FIX-008 | 1 (过线判据取出边) | 1 | 0 | 0 |
| **合计** | **15** | **5** | **7** | **2** |

> KI-003 的两项与 MIG-002 的三项均只做了主机侧闭环仿真验证，**尚未上板**。
> 上板清单见 `claude修改说明.txt` 第四部分**第 8 节**（第六批专章。小节顺序就是建议的
> 上板顺序：8.1 车辆尺寸/传动比 → 8.2 转向符号 → 8.3 过线判据 → 8.4 location 复位 →
> 8.5 入库左右方位 → 8.6 陀螺量程 → 8.7 回归）。
