/**********************************************************************************************************************
 * \file control_kconfig.h
 * \brief Hardware & algorithm configuration constants.
 *
 * All pin mappings, frequencies, limits, and tuning defaults live here.
 * Change these to adapt to a different vehicle or wiring.
 *
 * Sections:
 *   1. Motor PWM hardware
 *   2. Incremental encoder hardware
 *   3. Servo PWM hardware
 *   4. Absolute encoder (SPI) hardware
 *   5. Ackermann vehicle parameters
 *   6. Speed PID defaults
 *   7. Path planner defaults
 *
 * \copyright BSD 3-Clause
 *********************************************************************************************************************/

#ifndef CONTROL_KCONFIG_H_
#define CONTROL_KCONFIG_H_

/* ACK_MIN_TURN_RADIUS_M 用 tanf() 由舵角派生, 需要 math.h。
 * 它只在运行期被求值 (park 参数消毒 / 曲率钳位), 不出现在静态初始化里。 */
#include <math.h>

/* =========================================================================
 * 1. Motor Drive — Left (rear-left wheel)
 * ========================================================================= */
#define MOTOR_DRV_OUTMAX        (5000)
#define MOTOR_DRV_FRE           (20000)
#define MOTOR_DRV_L_EN          (P00_8)
#define MOTOR_DRV_L_PH          (ATOM3_CH3_P00_12)
#define MOTOR_DRV_R_EN          (P02_7)
#define MOTOR_DRV_R_PH          (ATOM0_CH6_P02_6)
#define MOTOR_DRV_ZERO_PH       (5000)

#define MOTOR_DRV_SILID_EN      (0)
#define MOTOR_DRV_SILID_SIZE    (4)
#define MOTOR_DRV_LOWPASS_EN    (0)
#define MOTOR_DRV_LOWPASS_ALPHA (0.7f)

/* =========================================================================
 * 2. Incremental Encoders — Left & Right rear wheels
 * ========================================================================= */
#define MOTOR_ENC_L_TIMER       (TIM4_ENCODER)
#define MOTOR_ENC_L_CH1         (TIM4_ENCODER_CH1_P02_8)
#define MOTOR_ENC_L_CH2         (TIM4_ENCODER_CH2_P00_9)
#define MOTOR_ENC_R_TIMER       (TIM5_ENCODER)
#define MOTOR_ENC_R_CH1         (TIM5_ENCODER_CH1_P10_3)
#define MOTOR_ENC_R_CH2         (TIM5_ENCODER_CH2_P10_1)

#define MOTOR_ENC_SILID_EN      (0)
#define MOTOR_ENC_SILID_SIZE    (4)
#define MOTOR_ENC_LOWPASS_EN    (0)
#define MOTOR_ENC_LOWPASS_ALPHA (0.7f)

/* =========================================================================
 * 3. Steering Motor — 380 motor + gearbox + absolute encoder
 *
 * Same PWM freq / zero / outmax as drive motors (section 1).
 * Only the pin assignments differ.
 * ========================================================================= */
#define STEER_DRV_EN            (P15_1)
#define STEER_DRV_PH            (ATOM2_CH3_P15_0)

#define STEER_DRV_SILID_EN      (0)
#define STEER_DRV_SILID_SIZE    (4)
#define STEER_DRV_LOWPASS_EN    (0)
#define STEER_DRV_LOWPASS_ALPHA (0.7f)

/* =========================================================================
 * 4. Absolute Encoder — Steering angle (SPI)
 * ========================================================================= */
#define SERVO_ENC_SPI           (SPI_0)
#define SERVO_ENC_MOSI          (SPI0_MOSI_P20_14)
#define SERVO_ENC_MISO          (SPI0_MISO_P20_12)
#define SERVO_ENC_SCLK          (SPI0_SCLK_P20_11)
#define SERVO_ENC_CS            (P20_9)     /* P20_13 conflicts with ICM42688 CS */

#define SERVO_ENC_SILID_EN      (0)
#define SERVO_ENC_SILID_SIZE    (4)
#define SERVO_ENC_LOWPASS_EN    (0)
#define SERVO_ENC_LOWPASS_ALPHA (0.7f)

/* =========================================================================
 * 5. Ackermann Vehicle Parameters
 *
 * These MUST be calibrated per vehicle!
 * ========================================================================= */

/* ---- Geometry ---- */
#define ACK_WHEELBASE_M          (0.59f)     /* L: front-rear axle distance  */
#define ACK_TRACK_WIDTH_M        (0.60f)     /* W: rear wheel track width   */
#define ACK_WHEEL_RADIUS_M       (0.1336f)   /* r: effective rolling radius */

/* ---- Steering limits ---- */
/* ─────────────── 转向传动比: 电机轴 ↔ 路轮 (两个不同的角度域) ───────────────
 *
 * 绝对编码器装在 *电机轴* 上, abs_deg_per_count = 360/4096, 所以
 * encoder_get_phy() 给出的 angle_deg 是 **电机轴角度**。
 * 而 bicycle_inverse() 算出来的是 **路轮转角**。两者相差一个传动比:
 *
 *     ACK_STEER_ROAD_PER_MOTOR = 路轮转角 / 电机轴角度
 *
 * **名字里带方向是刻意的。** 上一版这个常量叫 ACK_STEER_GEAR_RATIO, 名字没有
 * 方向, 结果实测值 0.375 到手时第一反应是往"电机轴/路轮"那个方向套, 算出
 * 200° 的路轮转角 —— 一个不带方向的比值常量正是这类 bug 的成因, 所以改名。
 *
 * 实测值 0.375: 电机轴行程 75° × 0.375 = 28.125° 路轮转角。
 *   实测方法: 前轮打死到一侧, 读串口的舵角(电机轴 deg), 再用量角器量路轮的
 *   实际转角, 路轮 ÷ 电机轴。
 *   交叉验证: 给已知 (v,ω), 量路轮实际转角与 atan(ω·L/v) 比较。
 *
 * 标定之前的状态 (已修): 舵机 PID 的目标在路轮域、反馈在电机轴域, PID 会调到
 * "电机轴角 == 指令路轮角", 于是实际路轮转角 = 指令 × 0.375, 也就是只打到
 * 应有转角的 37.5% —— 方向永远打不够, 横向偏差回不来。
 * ------------------------------------------------------------------------- */
#define ACK_STEER_ROAD_PER_MOTOR (0.375f)    /* 路轮/电机轴, 实测 2026-08-01 */
#define ACK_STEER_MOTOR_MAX_DEG  (75.0f)     /* 电机轴机械行程 [deg] (实测)  */

/* 路轮最大转角 = 电机轴行程 × (路轮/电机轴) = 75 × 0.375 = 28.125°。
 * 原来这里写死 1.13f(65°), 而 chassis kDefaultConfig 写 1.3f, steer_cfg 写 75°,
 * 三处互不一致, 且 65° 是改机械之前的旧值、75°/1.3rad 是电机轴角被当成了路轮角。
 * 现在统一由此派生, 三处不可能再各自漂移。 */
#define ACK_MAX_STEER_ANGLE_DEG  (ACK_STEER_MOTOR_MAX_DEG * ACK_STEER_ROAD_PER_MOTOR)
#define ACK_MAX_STEER_ANGLE_RAD  (ACK_MAX_STEER_ANGLE_DEG * 0.01745329f)

#define ACK_MAX_STEER_RATE_RADS  (3.0f)      /* Max steering rate [rad/s]   */

/* 逆运动学 δ = atan(ω·L/v) 里 |v| 的下限, 防近零速除法爆掉。
 * 取值意义: 低于此速度时转向角按该速度计算, 通常会饱和到机械限位
 * (= 以最小转弯半径转), 这是近零速下的正确响应。 */
#define BICYCLE_V_EPS_MS         (0.05f)

/* ─────────────────────── 最小可行转弯半径 ───────────────────────
 *
 * 有 *两个* 独立约束, 取更严的那个:
 *
 *   a) 转向机构:  R >= L / tan(δ_road_max)
 *   b) 后轮差速:  R >= W/2
 *      后轴 ICR 在轴线上距中心 R 处, 内侧轮速 v_inner = v·(1 − (W/2)/R)。
 *      R < W/2 时 v_inner 变负 —— 差速要求内侧后轮 *反转*; 而且此时前内侧轮
 *      需要的转角 atan(L/(R − W_f/2)) 分母为负, 阿克曼机构根本做不出来。
 *      本车 W=0.60 → W/2=0.30 m, 这条约束很硬。
 *      再乘 1.2 留余量: 贴着 W/2 转意味着内侧轮目标速度≈0, 落在电机死区和
 *      PID min_output 区间里, 实际会走不动或抖。
 *
 * 原来写死 (ACK_WHEELBASE_M / 2.1445f), 2.1445 = tan(1.13rad):
 * 既基于改机械之前的旧舵角, 又是 *电机轴域* 的角度 (路轮角要除以传动比),
 * 而且完全没有考虑约束 b)。
 * ------------------------------------------------------------------------- */
#define ACK_MIN_TURN_RADIUS_STEER_M  (ACK_WHEELBASE_M / tanf(ACK_MAX_STEER_ANGLE_RAD))
#define ACK_MIN_TURN_RADIUS_DIFF_M   (ACK_TRACK_WIDTH_M * 0.5f * 1.2f)
#define ACK_MIN_TURN_RADIUS_M                                            \
    (ACK_MIN_TURN_RADIUS_STEER_M > ACK_MIN_TURN_RADIUS_DIFF_M            \
        ? ACK_MIN_TURN_RADIUS_STEER_M : ACK_MIN_TURN_RADIUS_DIFF_M)

/* ---- Encoder ----
 * !! 这个值已经没有任何代码引用, 而且是错的 !!
 * 增量编码器的换算走 control_encoder.c 的 inc_speed_factor
 * (= 2πr/counts_per_rev = 0.0000256366534 m/count → 实际约 32743 counts/rev)。
 * 1320 是早期"330线×4"的旧值, 与实际相差 25 倍。保留只为提示别再引用它。 */
#define ACK_ENC_COUNTS_PER_REV   (1320.0f)   /* DEPRECATED — 见上, 勿引用   */

/* ---- Servo calibration ---- */
#define ACK_STEER_DUTY_CENTER    (5000)      /* PWM duty at steer = 0°      */
#define ACK_STEER_DEG_PER_DUTY   (0.087890625f) /* ° per duty tick          */

/* =========================================================================
 * 6. Speed PID Default Gains
 *
 * duty range: ±5000 ticks,  speed range: ~±2.5 m/s
 * ========================================================================= */
#define SPEED_KP_DEFAULT         (5000.0f)
#define SPEED_KI_DEFAULT         (3000.0f)
#define SPEED_KD_DEFAULT         (0.0f)
#define SPEED_FF_DEFAULT         (1500.0f)    /* duty per m/s feed-forward */
#define SPEED_INTEG_LIMIT        (1500.0f)
#define SPEED_OUTPUT_LIMIT       (5000.0f)
#define SPEED_ACCEL_LIMIT        (25000.0f)   /* ticks/s² (full range in 0.2s) */
#define SPEED_DEADZONE_MS        (0.01f)      /* 1 cm/s dead-zone */

/* =========================================================================
 * 7. Steer PID Defaults
 * ========================================================================= */
#define STEER_KP_DEFAULT         (180.0f)     /* duty ticks per degree error  */
#define STEER_KI_DEFAULT         (5.0f)
#define STEER_KD_DEFAULT         (200.0f)
#define STEER_OUTPUT_LIMIT       (4000.0f)
#define STEER_INTEG_LIMIT        (1000.0f)
#define STEER_DEADZONE_DEG       (0.1f)
#define STEER_MAX_ANGLE_DEG      (65.0f)

/* =========================================================================
 * 8. Path Planner Defaults
 * ========================================================================= */
/* ─────────────────────── 前视距离下限 ───────────────────────
 *
 * Pure Pursuit 的曲率上限是 κ = 2·sin(α)/Ld ≤ 2/Ld, 也就是说它 *能要求的
 * 最小转弯半径就是 Ld/2*。要让车真的跟得上, 必须
 *
 *     Ld / 2  >=  R_min      →      Ld >= 2 · R_min
 *
 * 本车三条下限 (取最大):
 *     内侧轮不反转:   Ld >= 2·(W/2)      = 0.60 m   ← 与舵角/传动比无关
 *     经验值 >=1×轴距: Ld >= L            = 0.59 m   ← 与舵角/传动比无关
 *     不超舵角限位:   Ld >= 2·R_min_steer          ← 取决于传动比
 *
 * 原来是 0.4 m, 意味着规划器会要求 R = 0.20 m —— 低于半轮距 0.30 m。
 * 那不是"偶尔", 而是恰好在拐角和位姿受扰时触发, 也就是最需要它管用的时候:
 * 舵角饱和 + 内侧轮反转 + 转向振荡。
 *
 * 严格的可行性条件是 Ld >= 2·R_min。标定后 R_min = 1.104 m (由转向机构主导),
 * 那要求 Ld >= 2.21 m —— 对 0.59 m 轴距的车过大 (3.7×轴距), 会让弯道切得极狠。
 *
 * 但 2·R_min 是 *最坏情况* (α=±90°, 即前视点正对车侧) 的界。稳态跟踪时 α 很小,
 * 实际要求的曲率远低于 2/Ld; 而 α 真的很大的那些拍已经有曲率钳位兜住。
 * 所以这里按 *实测* 取值, 判据是"舵角不饱和"。
 *
 * 主机仿真扫描 (5×5m 方形路径, cyclic, 跑 120s):
 *     Ld     舵角饱和占比    走过范围超出方形
 *     0.60      37.0%          ±0.43 m
 *     0.75      29.9%          ±0.26 m
 *     1.20       0.0%          ±0.16 m     ← 取这个
 *     1.50       0.0%          ±0.19 m
 * 1.20 m = 2.0 × 轴距, 落在 Pure Pursuit 的常规区间, 且是饱和归零的最小值。
 * 再往大只会让弯道切得更狠而没有收益。
 *
 * 注意 0.75 (上一版取的值) 会让舵角有 30% 的拍处于饱和 —— 那正是"规划器要求
 * 车辆做不到的动作"的直接表现, 只看"最大横向偏差"这个指标看不出来
 * (那个指标被弯道切角主导了)。所以判据要看饱和占比。
 *
 * 弯道切角是 *物理下限*, 不是调参问题: 90° 直角以 R_min=1.104 m 过弯,
 * 切角深度 = R(√2−1) ≈ 0.46 m, 任何 Ld 都消不掉。
 * 这也意味着 kTestPath 的直角对本车偏急 —— ABORT_CROSS_TRACK_M=0.60 m 只剩
 * 0.14 m 余量。实车若频繁误触发 CROSS_TRACK, 优先把测试路径的直角改成
 * R>=1.2 m 的圆角, 而不是放宽 ABORT 门限。 */
#define PATH_LOOKAHEAD_MIN_M     (1.20f)      /* Min lookahead distance      */
#define PATH_LOOKAHEAD_GAIN_S    (0.3f)       /* Speed-dependent gain [s]    */
#define PATH_MAX_SPEED_MS        (2.0f)       /* Max forward speed           */
#define PATH_MAX_ACCEL_MS2       (1.0f)       /* Max acceleration            */
#define PATH_MAX_DECEL_MS2       (1.5f)       /* Max deceleration            */
#define PATH_MAX_OMEGA_RADS      (3.0f)       /* Max angular rate            */
#define PATH_GOAL_TOLERANCE_M    (0.1f)       /* Waypoint arrival radius     */

/* 侧向加速度上限 → 弯道限速 v = sqrt(a_lat / |κ|)。
 * 这是比"角速度超过阈值才减速"更早、更物理的减速依据: 前视点本身就在前方
 * Ld 处, 由它算出的曲率天然是预览量。
 * 取值按轮胎附着: 0.3~0.5 g 是室内地面的保守值。 */
#define PATH_MAX_LAT_ACCEL_MS2   (3.0f)

/* 终点减速: v ≤ sqrt(2·decel·剩余距离), 保证能停在终点而不是冲过去 */
#define PATH_STOP_SPEED_MS       (0.05f)      /* 低于此速视为已停          */

/* 倒车时的前视距离缩放。倒车轨迹半径小, 前视距离必须跟着缩短,
 * 否则前视点越过库位, 轨迹会被"抹平"而入不进去。 */
#define PATH_REVERSE_LD_SCALE    (0.5f)

/* 单个控制周期内最多推进几个航点 —— 防死循环的硬上界。
 * 循环路径下若车辆偏离到所有航点都判"已通过", 没有这个上界会无限绕,
 * 而 path_update() 跑在 250Hz 控制中断里。
 * 物理上限: 2 m/s × 4ms = 8mm, 点距 5cm 时一帧连一个都跨不过, 16 极宽松。 */
#define PATH_MAX_ADVANCE_PER_TICK (16)

/* =========================================================================
 * 11. 倒车入库 (阶段 4) + 路径录制 (阶段 3) + 任务状态机 (阶段 5)
 * ========================================================================= */

/* ---- 倒车入库几何 (见 control_park.h 的推导) ---- */

/* 圆弧半径。取 1.25 × 最小转弯半径留余量 —— 贴着机械限位转意味着舵机
 * 全程饱和, 任何跟踪误差都无法用打更多舵来修正。
 * 0.275 × 1.25 ≈ 0.34 m */
#define PARK_TURN_RADIUS_M       (ACK_MIN_TURN_RADIUS_M * 1.25f)

/* d1: 打舵前先直线倒车的距离。给 Pure Pursuit 一段直线把航向误差收敛掉,
 * 再进圆弧。0 也合法, 但入库成功率会明显下降。
 * 0.25 → 0.50: 收敛一段航向误差至少要走过一个前视距离 (0.6 m) 的量级,
 * 0.25 m 连半个前视距离都不到, 进圆弧时航向还没对正。 */
#define PARK_BACKUP_BEFORE_M     (0.50f)

/* d2: 转过 90° 后再往库内倒的深度。
 * 0.30 → 0.80: 必须 *大于车身长度*, 否则车尾进库了车头还在库外。
 * 轴距就有 0.59 m, 加上前后悬整车约 0.8~0.9 m。
 * (路径是按后轴中点生成的, 车身比路径大一圈, 这一点务必记住。) */
#define PARK_SLOT_DEPTH_M        (0.80f)

/* 航点间距。必须远小于前视距离 (倒车时前视距离 =
 * PATH_LOOKAHEAD_MIN_M × PATH_REVERSE_LD_SCALE = 0.20 m), 否则前视圆
 * 与折线求交会退化。 */
#define PARK_WAYPOINT_STEP_M     (0.05f)

/* 倒车速度 (正数, 生成路径时取负)。倒车入库靠精度不靠速度。 */
#define PARK_SPEED_MS            (0.25f)

/* 入库时的航点到达半径。
 *
 * 原来取 0.5×点距 = 0.025 m。对 0.60 m 宽的车来说这个值不现实 ——
 * EKF 位姿本身就有几厘米的漂移和噪声, 2.5 cm 的到达半径等于永远进不了,
 * 只能靠过线判据推进; 而末点没有"下一点"可以做过线判据, 于是路径永远
 * 判不完 (靠 ABORT 超时收场)。
 *
 * 现在取 0.10 m: 大于 EKF 噪声量级, 又远小于车宽, 仍然比巡线的 0.1 严格
 * (因为入库点距只有 0.05 m, 相对点距仍是 2 倍)。 */
#define PARK_GOAL_TOLERANCE_M    (0.10f)

/* 入库路径航点缓冲区容量。默认参数下需要
 *   d1: 0.25/0.05+1=6, 弧: (0.34×π/2)/0.05+1≈12, d2: 0.30/0.05+1=7
 *   合计 25 个点。留到 128 以便运行期调大 d1/d2/半径。 */
#define PARK_PATH_MAX_POINTS     (128)

/* ---- 路径录制 (阶段 3) ---- */

/* 录制缓冲区容量。1000 × sizeof(waypoint_t)(16B) = 16 KB, 放在 cpu0_dsram
 * (72 KB) 里很宽裕。按 RECORD_STEP_M=0.10 算可录 100 m 轨迹。 */
#define RECORD_MAX_POINTS        (1000)

/* 按位移采样: 距上一个记录点超过这个距离才记一个新点。
 * 不用定时采样 —— 车停着的时候会把缓冲区灌满同一个点。
 *
 * 必须 *大于* PATH_GOAL_TOLERANCE_M (0.1), 否则每个新航点一进入视野就落在
 * 到达半径内、立刻判"已通过", 过点判据退化成"只看半径", 入边过线那一层
 * 完全用不上。原来两者都是 0.10, 正好踩在这条线上。
 *
 * 0.25 对 0.59 m 轴距的车也更合适: 400 点可录 100 m (原来只有 40 m)。 */
#define RECORD_STEP_M            (0.25f)

/* 回放时给每个录制点的目标速度 */
#define RECORD_REPLAY_SPEED_MS   (0.3f)

/* ---- 任务状态机 ABORT 条件 (阶段 5) ---- */

/* 横向偏差超过这个值并持续 ABORT_CROSS_TRACK_TICKS 个控制周期 → ABORT。
 * 单拍超限就中止太敏感 (EKF 位姿本身有跳变), 所以要求连续超限。 */
#define ABORT_CROSS_TRACK_M      (0.60f)
#define ABORT_CROSS_TRACK_TICKS  (125)      /* 125 / 250Hz = 0.5 s */

/* 单个任务阶段的最长执行时间 → 超时 ABORT。
 * 防的是"路径跟踪卡住但没报错"这类静默失败 (例如航点推进被几何死角卡住)。 */
#define ABORT_STAGE_TIMEOUT_S    (60.0f)

/* nav_valid 连续无效多少拍就 ABORT。允许偶发的 seqlock 重试超限。 */
#define ABORT_NAV_INVALID_TICKS  (25)       /* 0.1 s */

/* =========================================================================
 * 9. Control Loop Rates
 * ========================================================================= */
#define CONTROL_ISR_RATE_HZ      (500)        /* IMU 节拍 = INS_IMU_ODR_HZ   */
#define CONTROL_LOOP_RATE_HZ     (200)        /* Chassis control + RC        */
#define CONTROL_TELEM_RATE_HZ    (10)         /* GPS + telemetry             */
#define CONTROL_ODOM_EKF_RATE_HZ (500)        /* Wheel odom → EKF feed      */

/* =========================================================================
 * 10. 遥控链路失控保护 (RC link failsafe)
 *
 *  !! 上板前必须确认: 上位机/遥控端要 *周期性* 发送 ANO 遥控帧 (功能码
 *     0x40), 而不是只在摇杆变化时才发。判活依据是收到校验通过的 0x40 帧,
 *     要求发送频率 >= 1000/RC_LINK_TIMEOUT_MS 才不会误触发。
 *     若你的上位机是事件驱动 (只在变化时发), 先把 RC_FAILSAFE_ENABLE 置 0,
 *     否则车辆会一直停在急停态。
 * ========================================================================= */
#define RC_FAILSAFE_ENABLE       (1)          /* 0 = 关闭链路超时保护        */
#define RC_LINK_TIMEOUT_MS       (500)        /* 无有效遥控帧超时 → 急停     */
#define RC_THROTTLE_NEUTRAL      (3)          /* 油门回中阈值 (rc_throttle)  */

/* control_isr_ctrl() 的实际频率 = CCU60_CH0 周期 4ms 的倒数。
 * (上面第 9 节的 CONTROL_LOOP_RATE_HZ=200 是过时的历史值, 别用它算超时) */
#define CONTROL_CTRL_RATE_HZ     (250)

/* 超时换算成控制周期数。
 * 刻意不用 system_getval_us(): 那个宏是 system_getval()/100, 而
 * system_getval() 内部做了 *1e8/stm_clk 的缩放并截断成 uint32, 回绕点不在
 * 2^32 上, 跨回绕做无符号相减会得到一个巨大的假差值 → 周期性误触发急停;
 * 它还按 IfxCpu_getCoreId() 取不同的 STM 模块, 两核时基并不相同。
 * 控制中断本身就是精确时基, 直接数中断次数最稳: uint32 @250Hz 可跑 198 天,
 * 且无符号相减跨回绕结果正确。 */
#define RC_LINK_TIMEOUT_TICKS    ((uint32_t)RC_LINK_TIMEOUT_MS * CONTROL_CTRL_RATE_HZ / 1000u)

#endif /* CONTROL_KCONFIG_H_ */
