# 车辆 ↔ 遥控端 通讯协议

> 对应代码: `code/control/control_remote.c`、`code/protocol/rcp_user.c`、
> `code/protocol/ano_receive.c`、`code/protocol/ano_send.c`
> 最后更新: 2026-07-31

本文是**唯一**的协议真相来源。README 里关于 `protocol_dispatcher` / `protocol_init()` /
"按 0xAB / 0xFF 帧头路由"的描述**全部过时**——那个文件已经不存在了，实际路由在
`rcp_user.c` 的 `uart_receive_8bit()` 里，按帧类型字节而不是帧头区分。

---

## 0. 物理层

| 项 | 值 |
|---|---|
| 接口 | UART2 |
| 引脚 | TX = P33_9, RX = P33_8 |
| 波特率 | 115200 |
| 格式 | 8N1, 无流控 |

> 注意 GPS 占用 UART3 (P15_6/P15_7)，调试口是 UART0。不要把遥控模块接到那两个上。

**115200 是硬约束**：底层 `IfxAsclin_write8()` 是逐字节全阻塞的，每字节 86.8 µs。
一帧 28 字节的遥测约 2.4 ms。所有上行速率的设计都基于这个数字。

---

## 1. 传输层：RCP 帧

**双向所有数据**都必须封装在这一层里。裸的 ANO 帧（直接以 0xAB 开头）会被丢弃。

```
偏移  0      1        2        3       4 .. 4+LEN-1
    0xFF  LEN_H    LEN_L    TYPE    payload
```

| 字段 | 长度 | 说明 |
|---|---|---|
| `0xFF` | 1 B | 固定帧头 (`UART_FRAM_HEAD`) |
| `LEN` | 2 B | payload 字节数，**大端** (`LEN_H` 在前) |
| `TYPE` | 1 B | `0` = JSON 帧, `1` = ANO 帧, `2` = GPS 帧(未用) |
| payload | LEN B | 见下 |

约束：`LEN ≤ 252`（接收缓冲区 256 B 减去 4 B 帧头）。超长帧会被静默丢弃并复位接收状态机。

- `TYPE=0`（`json_frame`）→ payload 是一段 **以 `\0` 结尾**的 JSON 文本，进 RCP 消息队列。
- `TYPE=1`（`imu_frame`）→ payload 是**一整帧完整的 ANO 报文**（含 ANO 自己的帧头和校验）。

> 车辆发 JSON 时 `LEN = strlen(json) + 1`，把结尾的 `\0` 也算进去了。
> 遥控端解析时按 `LEN` 收满，然后当 C 字符串用即可。

---

## 2. ANO 内层帧

```
偏移  0      1       2       3      4      5      6 .. 5+FLEN   6+FLEN   7+FLEN
    0xAB  S_ADDR  D_ADDR   ID   FLEN_L FLEN_H    DATA          SUM       ADD
```

| 字段 | 说明 |
|---|---|
| `0xAB` | ANO 帧头 |
| `S_ADDR` | 源地址 |
| `D_ADDR` | **目标**地址 —— 上下行就靠这个区分 |
| `ID` | 功能码 |
| `FLEN` | DATA 字节数，**小端** |
| `SUM`/`ADD` | Fletcher-8，见下 |

### 地址（上下行的唯一判据）

| 常量 | 值 | 含义 |
|---|---|---|
| `MY_ADDR` | `0xFD` | 车辆 |
| `PC_ADDR` | `0x11` | 遥控端 / 上位机 |

- **下行**（遥控端 → 车）：`S_ADDR=0x11`, **`D_ADDR=0xFD`**
- **上行**（车 → 遥控端）：`S_ADDR=0xFD`, **`D_ADDR=0x11`**

> ⚠️ **遥控端必须把 `D_ADDR` 填成 `0xFD`**，否则车辆会直接丢帧。
> 车载 `ano_check()` 的判据是 `data[2] != MY_ADDR → return 0`。
> 这样设计是为了防自发自收：无线透传模块回显、TX-RX 接反、地面站转发时，
> 车辆自己的遥测帧（`D_ADDR=0x11`）不会被当成遥控指令执行。
> 上下行**共用功能码 0x40**，所以地址是唯一的防护，不能省。

### 校验

```c
uint8_t sum = 0, add = 0;
for (i = 0; i < FLEN + 6; i++) {   // 从帧头 data[0] 起，到 DATA 结束
    sum += data[i];
    add += sum;
}
// sum 写入 data[FLEN+6]，add 写入 data[FLEN+7]
```

---

## 3. 下行：遥控摇杆（ANO 0x40）

`TYPE=1` 的 RCP 帧内嵌一帧 `ID=0x40`（`remote_control`）的 ANO 报文。

DATA 区是若干 **int16 小端**通道，从 CH0 开始连续排列：

| 通道 | DATA 偏移 | 含义 | 范围 | 车辆是否使用 |
|---|---|---|---|---|
| CH0 | 0..1 | 油门 | −100 .. +100 | ✅ `rc_throttle` |
| CH1 | 2..3 | 转角 | −80 .. +80 | ✅ `rc_steer` |
| CH2..CH9 | 4..19 | 保留（上行占用） | — | ❌ 忽略 |

**只发 CH0/CH1 是合法的**（`FLEN=4`）。车辆按 `FLEN` 决定解析几个通道，
不足的通道保持原值。`FLEN=20`（10 通道全发）也可以，CH2..CH9 会被忽略。

### 摇杆值到控制量的映射（车载侧，随模式变化）

| 模式 | CH0 → | CH1 → |
|---|---|---|
| `RAW_REMOTE` (1) | `duty = CH0 × 20` (±2000 ticks) | `duty_s = CH1 × 20` |
| `CLOSE_REMOTE` (2) | 轮速 `= CH0 × 0.005` (±0.5 m/s) | 舵角 `= CH1` (deg) |
| `STATE_REMOTE` (3) | `v = CH0 × 0.005` (±0.5 m/s) | `ω = CH1 × 0.01745` (±1.4 rad/s) |
| `INIT` / `AUTO` / `FOLLOW` | 忽略（内部清零） | 忽略 |

### ⚠️ 必须周期性发送

失控保护（`RC_FAILSAFE_ENABLE=1`）以**收到校验通过的 0x40 帧**作为链路判活依据：

- 超时 `RC_LINK_TIMEOUT_MS = 500 ms` → 立即急停，**所有模式**都停（含 AUTO）
- **建议发送频率 ≥ 20 Hz**（最低 4 Hz，留 2× 余量）
- **必须周期发，不能只在摇杆变化时发**
- 上电后车辆默认处于"链路丢失"态，收到第一帧才解锁
- 断链恢复后**还要求油门回中**（`|CH0| ≤ 3`）才真正放行 —— 防止带着断链前的旧油门窜车

只有真正带了油门通道（`FLEN ≥ 2`）的帧才算有效帧。`FLEN=0` 的空帧骗不过失控保护。

如果遥控端做不到周期发送，先把 `RC_FAILSAFE_ENABLE` 改成 0，否则车会一直停在急停态。

---

## 4. 下行：JSON 指令

`TYPE=0` 的 RCP 帧，payload 是 JSON 文本 + `\0`。三种 category。

### 4.1 `signal` —— 无参/带参动作

无参（`tag="void"`）：

```json
{"category":"signal","load":{"name":"estop","tag":"void","stuff":{}}}
```

带参（`tag="double"`）：

```json
{"category":"signal","load":{"name":"park","tag":"double","stuff":{"double":1}}}
```

#### 信号全表

**安全与模式**

| name | tag | 作用 |
|---|---|---|
| `estop` | void | 置手动急停闩锁，同时中止任务。**任何时候都应该能发** |
| `arm` | void | 解除手动急停闩锁（链路闩锁不受影响）。日常解锁用这个 |
| `reset` | void | 轻量复位：任务回 IDLE + 清里程计/PID 状态 + 解除急停 |
| `store` | void | 参数掉电保存 —— **未实现**，车辆会打印一行提示。不要依赖 |
| `mode` | void | 模式 +1，超过 5 回 0（老式递增切换） |
| `setmode` | double | **显式设定模式**，`stuff.double` = 0..5，见下表 |

模式编号（`app_mode_t`）：

| 值 | 模式 | 说明 |
|---|---|---|
| 0 | `INIT` | 底盘 DISABLED，不输出 |
| 1 | `RAW_REMOTE` | 直接 PWM 遥控（无闭环） |
| 2 | `CLOSE_REMOTE` | 轮速 + 舵角闭环遥控 |
| 3 | `STATE_REMOTE` | (v, ω) 自行车模型遥控 |
| 4 | `AUTO` | 自主路径跟踪（录制回放 / 倒车入库都在这个模式下跑） |
| 5 | `FOLLOW` | 保留，当前等同 DISABLED |

**阶段 3：路径录制 / 回放**

| name | tag | 作用 |
|---|---|---|
| `rec_start` | void | 开始录制（清空上次录的点）。只能从 IDLE/DONE 进入 |
| `rec_stop` | void | 结束录制，串口打印录到的点数 |
| `replay` | void | 回放录制的路径（单次）。需要 ≥ 2 个点 |
| `replay_loop` | void | 循环回放 |

录制说明：按**位移**采样，每 `RECORD_STEP_M = 0.10 m` 记一个点，上限
`RECORD_MAX_POINTS = 400` 点（约 40 m 轨迹）。车停着不会灌满缓冲区。
溢出后 `mission` 遥测的 overflow 位会置起来。
录制过程中人手动开车（用 `CLOSE_REMOTE` 或 `STATE_REMOTE` 模式）。

**阶段 4：倒车入库**

| name | tag | 作用 |
|---|---|---|
| `park_l` | void | **倒车入左后方库位** |
| `park_r` | void | **倒车入右后方库位** |
| `park` | double | `stuff.double`: `0` = 左后方, `1` = 右后方 |

> `park_l` / `park_r` 和 `park` 完全等价，只是接口形态不同：
> 物理遥控器按键适合一键一信号（`park_l`/`park_r`），
> 上位机 GUI 适合一个下拉框 + 一个按钮（`park`）。
>
> 三者都会**自动把模式切到 AUTO**，不需要遥控端先发 `setmode`。

**阶段 5：任务中止**

| name | tag | 作用 |
|---|---|---|
| `abort` | void | 主动中止当前任务（进 ABORT 闩锁） |
| `m_reset` | void | 把任务状态从 ABORT/DONE 清回 IDLE |

> ABORT 是**闩锁**：中止条件消失也不会自动恢复，必须显式发 `m_reset`。
> 这是刻意的 —— 否则"中止"等于没中止。

### 4.2 `data` —— 参数读写

写：

```json
{"category":"data","load":{"name":"speed_kp","tag":"float","length":1,"stuff":[800.0]}}
```

`stuff` 是**数组**，长度由 `length` 给出（车辆会按注册长度截断，取两者较小值）。

#### 可写参数

| name | tag | 长度 | 含义 | 默认 |
|---|---|---|---|---|
| `speed_kp` | float | 1 | 速度环 Kp（左右轮共用） | 5000 |
| `speed_ki` | float | 1 | 速度环 Ki | 2000 |
| `steer_kp` | float | 1 | 舵机环 Kp | 180 |
| `steer_kd` | float | 1 | 舵机环 Kd | 200 |
| `park_r_m` | float | 1 | 入库圆弧半径 R [m]，`0` = 用默认 | 0 |
| `park_d1` | float | 1 | 转弯前直线倒车距离 [m]，`0` = 用默认 | 0 |
| `park_d2` | float | 1 | 转过 90° 后倒入库内深度 [m]，`0` = 用默认 | 0 |
| `park_v` | float | 1 | 倒车速度 [m/s]，`0` = 用默认 | 0 |

PID 参数**写完立刻生效**（主循环轮询到变化就下发到底盘，不清积分项）。
入库参数只影响**下一次** `park_*` 调用。

入库参数的安全约束（车载侧强制，不依赖遥控端）：
- `park_r_m` 小于机械最小转弯半径 `ACK_MIN_TURN_RADIUS_M ≈ 0.52 m` 时会被抬到该值
- 参数导致航点数超过 `PARK_PATH_MAX_POINTS = 128` 时**整条路径不生成**，入库被拒绝
  （宁可不动，也不倒半条路径 —— 半条路径会让车倒到库外就以为完成了）

#### 只读遥测参数

| name | tag | 长度 | 内容 |
|---|---|---|---|
| `pose` | float | 3 | ENU 位姿: `x[m], y[m], theta[rad]`（theta 数学角, CCW 正） |
| `euler` | float | 3 | `roll, pitch, yaw` [rad]（yaw 北为 0, 顺时针正） |
| `vel_ned` | float | 3 | `vn, ve, vd` [m/s] |
| `wheel` | float | 3 | `左轮速[m/s], 右轮速[m/s], 舵角[deg]` |
| `pid_now` | float | 4 | **当前生效**的 `speed_kp, speed_ki, steer_kp, steer_kd` |
| `mission` | float | 6 | `state, abort_reason, progress, cross_track[m], record_count, park_side` |
| `health` | float | 4 | `nav_valid, estop, rc_link_ok, filter_mode` |

`mission[0]` 状态码：`0`=IDLE `1`=RECORDING `2`=REPLAY `3`=PARKING `4`=DONE `5`=ABORT
`mission[1]` 中止原因：`0`=无 `1`=位姿无效 `2`=急停 `3`=横向偏差 `4`=超时 `5`=无路径 `6`=缓冲区 `7`=用户
`mission[5]` 库位方位：`0`=左后方 `1`=右后方
`health[3]` EKF 模式：`0`=init `1`=tilt对准 `2`=导航 `3`=故障

> 写 `pid_now`/`pose` 这类只读项不会被拒绝（RCP 没有只读概念），但下一个遥测周期
> （50 ms）就会被车辆覆盖回真值。别拿它们当可写参数用。

### 4.3 `request` —— 请求回读

```json
{"category":"request","load":{"category":"data","name":"pose"}}
```

车辆会回一帧 `TYPE=0` 的 JSON：

```json
{"category":"data","load":{"name":"pose","tag":"float","length":3,"stuff":[1.23,4.56,0.78]}}
```

用途：调参后确认写进去了（读 `pid_now`）、按需拉取遥测、检查任务状态。

> 请求一个**未注册的名字**是安全的（返回 0，不回帧），不会让车辆跑飞 —— 这一条
> 以前会 NULL 解引用，已修。

---

## 5. 上行：遥测

### 5.1 二进制遥测（ANO，周期推送）

节拍 20 Hz，**每拍只发一种报文，四种轮转**，所以每种实际 **5 Hz**。

之所以轮转而不是一次全发：串口是全阻塞的，四种报文一次发完超过 10 ms，
而这段代码和 RCP 指令处理共享 CPU0 主循环，会明显推迟指令响应。

| 轮次 | ID | 名称 | FLEN | DATA 布局 |
|---|---|---|---|---|
| 0 | `0x03` | 欧拉角 | 7 | `pitch×100`(i16), `roll×100`(i16), `yaw×100`(i16), `sta`(i8) |
| 1 | `0x32` | NED 位置 | 12 | `pN×1000`(i32), `pE×1000`(i32), `pD×1000`(i32) |
| 2 | `0x07` | NED 速度 | 6 | `vN×100`(i16), `vE×100`(i16), `vD×100`(i16) |
| 3 | `0x40` | 底盘+任务 | 20 | 10 × i16，见下 |

全部小端。`sta` = EKF filter_mode。

#### 轮次 3（`0x40`）通道定义

| 通道 | 内容 | 单位 |
|---|---|---|
| CH0, CH1 | **恒为 0** | — |
| CH2 | 左轮速 | mm/s |
| CH3 | 右轮速 | mm/s |
| CH4 | 舵角 | 0.01 deg |
| CH5 | 位姿 x (ENU 东) | cm |
| CH6 | 位姿 y (ENU 北) | cm |
| CH7 | 位姿 theta | 0.01 deg |
| CH8 | 状态字：`bit0-3`=任务状态, `bit4-7`=中止原因, `bit8-11`=app_mode | — |
| CH9 | 健康字：`bit0`=nav_valid, `bit1`=estop, `bit2`=rc_link_ok, `bit4+`=录制点数 | — |

> **CH0/CH1 恒为 0 是刻意的**：它们在下行里是油门/转角通道。上行如果填了值，
> 一旦链路被回环，车辆就等于在给自己发遥控指令。地址检查已经拦了这一层，
> 这里是第二道防线。

### 5.2 JSON 应答

只在收到 `request` 时回，格式见 §4.3。车辆**不会**主动周期推 JSON。

---

## 6. 遥控端需要增加的功能

按优先级排列。前两项是**必须**，否则车辆无法正常工作。

### P0 — 必须做，不做车就不动

1. **周期性发送 ANO 0x40 遥控帧，≥ 20 Hz**
   即使摇杆没动也要发。这是失控保护的判活依据，停发 500 ms 车辆立即急停。
   现在如果遥控端是事件驱动的（只在摇杆变化时发），车会一直停在急停态。

2. **`D_ADDR` 填 `0xFD`（`MY_ADDR`）**
   不是 `0x11`。填错车辆会静默丢掉所有遥控帧，表现和"没连上"完全一样。

3. **外层套 RCP 帧**
   `0xFF | LEN_H | LEN_L | 0x01 | <整帧ANO>`。裸 ANO 帧不会被解析。

### P1 — 自主功能的操作界面（本次新增的能力，遥控端还没有对应入口）

4. **模式切换按钮**（发 `setmode`，参数 0..5）
   现在只有递增式的 `mode` 信号，切到目标模式要连按且无法确认切到了哪个。
   建议做成 6 个互斥按钮或一个下拉框，并用遥测的 `CH8` 回显当前模式。

5. **路径录制三键**：`rec_start` / `rec_stop` / `replay`（+ 可选 `replay_loop`）
   录制时用 `CLOSE_REMOTE` 或 `STATE_REMOTE` 手动开一遍，然后回放。
   界面上要显示录到的点数（遥测 `mission[4]` 或 `CH9` 高位），并在
   overflow 时警告 —— 400 点满了之后后面的轨迹是丢掉的。

6. **倒车入库：必须能选左后方 / 右后方** ⭐
   这是本次要求的重点。两种做法任选（协议两种都支持）：
   - 两个独立按键 → 发 `park_l` / `park_r`（推荐给物理遥控器）
   - 一个"库位方位"选择器 + 一个"入库"按钮 → 发 `park` 带 `stuff.double` = 0/1

   **车辆没有任何传感器能看到库位**（无摄像头/ToF，阶段 6 不做），所以方位
   只能由操作者告知，车辆不会猜也不该猜。发错方向车就往错的方向倒。

   入库动作是"先直线倒 d1 → 90° 圆弧倒车 → 再直线倒 d2 入库"，以**按下按钮
   那一刻的车辆位姿**为基准。所以按之前要把车停到库位斜前方合适的位置：
   - 右后方库位：车头朝前，库位在车辆右后方，横向约 `R + d2`，纵向约 `d1 + R`
   - 默认参数 `R=0.65, d1=0.25, d2=0.30` → 横向 0.95 m，纵向 0.90 m

7. **中止按钮**：`abort`，以及**清中止**按钮 `m_reset`
   ABORT 是闩锁，没有 `m_reset` 就再也开不了下一个任务。这两个必须成对提供。

### P2 — 调参和监控（有了会好用很多）

8. **PID 调参界面**：写 `speed_kp` / `speed_ki` / `steer_kp` / `steer_kd`
   现在这四个参数**终于会真的生效了**（之前写进去但从不下发到底盘）。
   建议写完后 `request` 一次 `pid_now` 回读确认 —— 那个是底盘里真正在用的值。

9. **入库参数界面**：`park_r_m` / `park_d1` / `park_d2` / `park_v`
   填 0 表示用车载默认值。调这几个参数是提高入库成功率的主要手段。

10. **状态栏**：解析上行 `0x40` 的 CH8/CH9，显示
    任务状态、中止原因、app_mode、nav_valid、estop、rc_link、录制点数。
    尤其 **nav_valid** 要显眼 —— EKF 没对准完（约十几秒）之前 AUTO 模式不会动，
    没有这个指示会让人以为车坏了。

11. **横向偏差显示**：`request` `mission`，第 4 个元素。
    跟踪质量的直接指标，超过 `ABORT_CROSS_TRACK_M = 0.6 m` 持续 0.5 s 就会中止。

### P3 — 不要做的事

12. **不要依赖 `store` 信号**。参数掉电保存没有实现（本工程没有 flash 抽象层）。
    车辆会打印一行提示但不会真的保存。上电后需要重新下发参数。

13. **不要发送速度超过约 100 Hz 的 JSON 指令**。JSON 解析走 cJSON + malloc，
    在 CPU0 主循环里做。消息队列虽然已经改成每次排空（上限 8 条/次），
    但持续高速灌数据仍会挤占遥测和控制。摇杆用 ANO 二进制通道，别用 JSON。

14. **上行不要占用 CH0/CH1**。见 §5.1 的说明。

---

## 7. 典型时序

### 7.1 上电到能动

```
车辆                                    遥控端
 │ 上电, 链路丢失态 (不输出)
 │ EKF 静止对准 (十几秒, 车必须静止)
 │                          ←──── ANO 0x40 (油门=0), ≥20Hz 持续发
 │ 收到第一帧 + 油门回中 → 解除链路闩锁
 │                          ←──── signal setmode {double:2}   切 CLOSE_REMOTE
 │ 可以开了
 │                          ←──── request data "health"
 │ ────► JSON: health=[1,0,1,2]         nav_valid=1 → EKF 已对准
```

### 7.2 录制 → 回放

```
 ←──── signal setmode {double:2}     切手动模式
 ←──── signal rec_start
        (手动开一圈, 车辆按 0.1m 间距记点)
 ←──── signal rec_stop               车辆串口打印 "record stopped: N points"
 ←──── request data "mission"        确认 record_count 合理
 ←──── signal setmode {double:4}     切 AUTO
 ←──── signal replay
        (车辆自主跟踪, 跟完进 DONE)
 ←──── signal m_reset                回 IDLE, 准备下一个任务
```

### 7.3 倒车入库（右后方）

```
        (把车停到库位左前方, 车头朝前)
 ←──── request data "health"          先确认 nav_valid=1
 ←──── data park_r_m [0.65]           可选: 调整几何参数
 ←──── data park_d1   [0.25]
 ←──── data park_d2   [0.30]
 ←──── signal park_r                  ★ 指定右后方库位
        车辆自动切 AUTO, 生成路径, 开始倒车
        串口: "park RIGHT-REAR started: R=0.65 ... -> target (x, y, deg)"
 ←──── request data "mission"         轮询 state: 3=PARKING → 4=DONE
        (若变成 5=ABORT, 看 mission[1] 的原因)
 ←──── signal m_reset
```

出错时的 `mission[1]`：
- `1` 位姿无效 → EKF 没对准，或按按钮时 nav_valid 已经掉了
- `3` 横向偏差过大 → 起始位置离库位太远／几何参数不匹配
- `4` 超时 → 60 s 没倒完，通常是跟踪卡住
- `6` 缓冲区 → 参数太大导致航点数超过 128

---

## 8. 精度的现实预期

倒车入库在**理想仿真**下（无执行器误差、位姿完美）终点误差约 2 cm / 5.6°。
实车会明显差于这个数，主要来源：

1. **低速航向漂移（最大的一项）**
   没有磁力计（`ins_feed_mag()` 全工程无调用点），GPS 速度定向要求地速 > 2 m/s，
   而倒车入库恰好是 0.25 m/s。这段时间里航向只靠陀螺积分，是无界漂移的。

   缓解措施已经内建：入库路径以**按下按钮瞬间的位姿**为基准生成，所以只有
   入库动作执行期间（约 6 s）累积的漂移会影响结果，之前累积的绝对漂移被约掉。
   这是没有库位观测时能做到的最好结果。

2. **轮速量化**：0.04 m/s @ 250 Hz，除以轮距 0.2 m = 0.2 rad/s 的角速度量化。
   （所以路径跟踪用的是 EKF 位姿，不是轮式里程计。）

3. **执行器**：舵机 PID 跟不上 + 后轮差速在低速下的死区。

**要做到 cm 级入库，唯一的出路是终端相对观测（摄像头 / ToF 看库位）**，
也就是原计划的阶段 6。本次按要求未实现。
