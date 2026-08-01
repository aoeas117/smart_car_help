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
#define ACK_MAX_STEER_ANGLE_RAD  (1.13f)     /* ~65° mechanical limit       */
#define ACK_MAX_STEER_RATE_RADS  (3.0f)      /* Max steering rate [rad/s]   */

/* 逆运动学 δ = atan(ω·L/v) 里 |v| 的下限, 防近零速除法爆掉。
 * 取值意义: 低于此速度时转向角按该速度计算, 通常会饱和到机械限位
 * (= 以最小转弯半径转), 这是近零速下的正确响应。 */
#define BICYCLE_V_EPS_MS         (0.05f)

/* 最小转弯半径 R_min = L / tan(δ_max)。倒车入库的圆弧半径必须 >= 这个值。
 * 默认几何: 0.59 / tan(65°) = 0.59 / 2.1445 ≈ 0.275 m */
#define ACK_MIN_TURN_RADIUS_M    (ACK_WHEELBASE_M / 2.1445f)

/* ---- Encoder ---- */
#define ACK_ENC_COUNTS_PER_REV   (1320.0f)   /* 330 lines × 4 (quadrature)  */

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
#define PATH_LOOKAHEAD_MIN_M     (0.4f)       /* Min lookahead distance      */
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
 * 再进圆弧。0 也合法, 但入库成功率会明显下降。 */
#define PARK_BACKUP_BEFORE_M     (0.25f)

/* d2: 转过 90° 后再往库内倒的深度 */
#define PARK_SLOT_DEPTH_M        (0.30f)

/* 航点间距。必须远小于前视距离 (倒车时前视距离 =
 * PATH_LOOKAHEAD_MIN_M × PATH_REVERSE_LD_SCALE = 0.20 m), 否则前视圆
 * 与折线求交会退化。 */
#define PARK_WAYPOINT_STEP_M     (0.05f)

/* 倒车速度 (正数, 生成路径时取负)。倒车入库靠精度不靠速度。 */
#define PARK_SPEED_MS            (0.25f)

/* 入库时的航点到达半径。必须比巡线用的 PATH_GOAL_TOLERANCE_M (0.2) 小得多 ——
 * 0.2 m 的到达半径在 0.05 m 点距下会一次吞掉 4 个点, 车还在库口就判"到了"。
 * 取 0.5 × 点距, 保证只能靠"越过切向垂线"那一条判据推进。 */
#define PARK_GOAL_TOLERANCE_M    (PARK_WAYPOINT_STEP_M * 0.5f)

/* 入库路径航点缓冲区容量。默认参数下需要
 *   d1: 0.25/0.05+1=6, 弧: (0.34×π/2)/0.05+1≈12, d2: 0.30/0.05+1=7
 *   合计 25 个点。留到 128 以便运行期调大 d1/d2/半径。 */
#define PARK_PATH_MAX_POINTS     (128)

/* ---- 路径录制 (阶段 3) ---- */

/* 录制缓冲区容量。1000 × sizeof(waypoint_t)(16B) = 16 KB, 放在 cpu0_dsram
 * (72 KB) 里很宽裕。按 RECORD_STEP_M=0.10 算可录 100 m 轨迹。 */
#define RECORD_MAX_POINTS        (1000)

/* 按位移采样: 距上一个记录点超过这个距离才记一个新点。
 * 不用定时采样 —— 车停着的时候会把缓冲区灌满同一个点。 */
#define RECORD_STEP_M            (0.10f)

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
