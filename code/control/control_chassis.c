/**********************************************************************************************************************
 * \file control_chassis.c
 * \brief Chassis motion orchestrator implementation.
 *
 * Internal control flow (chassis_control, called at 200-1000 Hz):
 *
 *   MODE_DISABLED → zero outputs, no PWM write
 *   MODE_DIRECT   → pass-through duty → motor_output
 *   MODE_VELOCITY → bicycle_inverse(v,ω) → speed PID → motor_set_all → motor_output
 *   MODE_AUTO     → path_update → bicycle_inverse → speed PID → motor_set_all → motor_output
 *
 * All modes:  bicycle_forward (odometry always runs).
 *
 * \copyright BSD 3-Clause
 *********************************************************************************************************************/

#include "control_chassis.h"
#include "zf_driver_timer.h"    /* system_getval_us */
#include <math.h>
#include <string.h>
#include <stdio.h>

/* =========================================================================
 * 1. Default Configuration
 * ========================================================================= */

/* 几何和限位一律引用 control_kconfig.h, 不再在这里写第二份数字。
 *
 * 原来这里写死 wheelbase/track_width/wheel_radius 和 max_steer_angle=1.3f,
 * 与 kconfig 的 ACK_* 各写一份 —— 而 max_steer_angle 那一份是 *电机轴* 角度
 * (注释还写着 "~65°", 实际 1.3rad=74.5°), kconfig 又是另一个值 1.13rad。
 * 三处互不一致, 且 control_park 只看 kconfig 那一份, 于是入库用的最小转弯
 * 半径和 bicycle 实际钳位的角度对不上。现在统一由 kconfig 派生。 */
static const chassis_config_t kDefaultConfig = {
    .bike_cfg = {
        .wheelbase          = ACK_WHEELBASE_M,
        .track_width        = ACK_TRACK_WIDTH_M,
        .wheel_radius       = ACK_WHEEL_RADIUS_M,
        /* **路轮** 转角上限 = 电机轴行程 / 传动比 (见 kconfig 的说明)。
         * bicycle_clamp_steer() 用它钳位, 必须是路轮域。 */
        .max_steer_angle    = ACK_MAX_STEER_ANGLE_RAD,
        .max_steer_rate     = ACK_MAX_STEER_RATE_RADS,
    },
    .speed_cfg = {
        [SPEED_CH_LEFT]  = { .kp = 5000.0f, .ki = 3500.0f, .kd = 0.0f,
                             .ff_gain = 0.0f, .friction_ff = 0.0f,
                             .min_output = 150.0f,
                             .output_limit = 2000.0f, .accel_limit = 0,
                             .deadzone = 0 },
        [SPEED_CH_RIGHT] = { .kp = 5000.0f, .ki = 3500.0f, .kd = 0.0f,
                             .ff_gain = 0.0f, .friction_ff = 0.0f,
                             .min_output = 150.0f,
                             .output_limit = 2000.0f, .accel_limit = 0,
                             .deadzone = 0 },
    },
    .path_cfg = {
        .mode           = PATH_MODE_DIRECT,
        .lookahead_min  = PATH_LOOKAHEAD_MIN_M,   /* 0.4 → 1.20: 见 kconfig 的实测扫描 */
        .lookahead_gain = PATH_LOOKAHEAD_GAIN_S,
        .max_speed      = PATH_MAX_SPEED_MS,
        .max_accel      = PATH_MAX_ACCEL_MS2,
        .max_decel      = PATH_MAX_DECEL_MS2,
        .max_omega      = PATH_MAX_OMEGA_RADS,
        .goal_tolerance = PATH_GOAL_TOLERANCE_M,
    },
    .steer_cfg = {
        .kp = 180.0f, .ki = 0.0f, .kd = 200.0f,
        .output_limit = 4000.0f, .integrator_limit = 1000.0f,
        .deadzone_deg = 0.1f,
        /* 舵机 PID 整体工作在 **电机轴域** (增益就是在那个域标的),
         * 所以这里的限位用电机轴行程, 不是路轮角。 */
        .max_angle_deg = ACK_STEER_MOTOR_MAX_DEG,
    },
    .loop_rate_hz       = 250.0f,
};

/* =========================================================================
 * 2. 底盘初始化
 * ========================================================================= */

bool chassis_init(chassis_t* ch, const chassis_config_t* config)
{
    if (!ch) return false;

    printf("[chassis 0/5] >>> config is loading...\r\n");
    /* ---- 加载配置 ---- */
    if (config) ch->config = *config;
    else        ch->config = kDefaultConfig;
    printf("[chassis 1/5] <<< config is ok !\r\n");

    /* ---- 初始化设备 ---- */
    printf("[chassis 1/5] >>> motor init is going...\r\n");
    motor_init(&ch->motor, NULL);
    printf("[chassis 2/5] <<< motor init is ok !\r\n");

    printf("[chassis 2/5] >>> encoder init is going...\r\n" );
    encoder_init(&ch->encoder, NULL);
    printf("[chassis 3/5] >>> encoder init is ok !\r\n");


    /* --- 控制器初始化 --- */
    printf("[chassis 3/5] >>> controller init is going...\r\n");
    speed_controller_init(&ch->speed_ctrl, ch->config.speed_cfg);
    steer_controller_init(&ch->steer_ctrl, &ch->config.steer_cfg);
    bicycle_init(&ch->bike, &ch->config.bike_cfg);
    path_init(&ch->path, &ch->config.path_cfg);
    printf("[chassis 4/5] <<< controller init is ok !\r\n");

    /* ---- 系统状态初始化 ---- */
    printf("[chassis 4/5] >>> state init is going... \r\n");
    memset(&ch->state, 0, sizeof(ch->state));
     ch->state.mode   = CHASSIS_MODE_DISABLED;
     ch->state.estop  = false;
     ch->cmd_v        = 0.0f;
     ch->cmd_omega    = 0.0f;
     ch->last_steer_angle = 0.0f;
    ch->last_control_us  = 0;
    printf("[chassis 5/5] <<< state init is ok !\r\n");
    return true;
}

void chassis_estop(chassis_t* ch)
{
    if (!ch) return;

    /* 先把占空比清零并立即刷新 PWM, 再拉低 EN。
     * 只拉 EN 会把上一帧的占空比留在 CCU6/GTM 寄存器里, 一旦后续
     * motor_enable() 重新使能, 在 motor_output() 写入新值之前会有一个
     * 带着旧占空比的窗口。 */
    motor_set_all(&ch->motor, 0, 0, 0);
    motor_output(&ch->motor);

    /* Kill all motor outputs */
    motor_disable(&ch->motor, MOTOR_CH_LEFT);
    motor_disable(&ch->motor, MOTOR_CH_RIGHT);
    motor_disable(&ch->motor, MOTOR_CH_SERVO);

    /* 急停: 硬复位速度控制器 (清零输出) */
    speed_hard_reset_all(&ch->speed_ctrl);
    steer_reset(&ch->steer_ctrl);

    ch->state.mode  = CHASSIS_MODE_DISABLED;
    ch->state.estop = true;
    ch->state.v     = 0.0f;
    ch->state.omega = 0.0f;
    ch->cmd_v       = 0.0f;
    ch->cmd_omega   = 0.0f;
}

void chassis_clear_estop(chassis_t* ch)
{
    if (!ch) return;

    /* 仅解除急停闩锁, 不动里程计/路径。
     * chassis_set_mode() 在 state.estop 为真时会拒绝离开 DISABLED,
     * 所以解除急停必须清这个标志, 否则底盘永远无法重新使能。
     * 输出保持零 (由 chassis_estop 清过), 下一个控制周期再写新值。 */
    ch->state.estop = false;
}

void chassis_reset(chassis_t* ch)
{
    if (!ch) return;

    speed_reset_all(&ch->speed_ctrl);
    steer_reset(&ch->steer_ctrl);
    bicycle_reset_odom(&ch->bike);
    path_clear(&ch->path);

    ch->state.mode  = CHASSIS_MODE_DISABLED;
    ch->state.estop = false;
    ch->cmd_v       = 0.0f;
    ch->cmd_omega   = 0.0f;
    ch->last_steer_angle = 0.0f;
}

/* =========================================================================
 * 4. 底盘控制API-模式设定
 * ========================================================================= */

void chassis_set_mode(chassis_t* ch, chassis_mode_t mode)
{
    if (!ch) return;
    if (ch->state.estop && mode != CHASSIS_MODE_DISABLED) return;

    /* Reset integrators on mode transitions */
    if (mode != ch->state.mode) {
        speed_reset_all(&ch->speed_ctrl);
        steer_reset(&ch->steer_ctrl);
    }

    ch->state.mode = mode;

    /* Re-enable motors when leaving disabled */
    if (mode != CHASSIS_MODE_DISABLED) {
        motor_enable(&ch->motor, MOTOR_CH_LEFT);
        motor_enable(&ch->motor, MOTOR_CH_RIGHT);
        motor_enable(&ch->motor, MOTOR_CH_SERVO);
    }
}

chassis_mode_t chassis_get_mode(const chassis_t* ch)
{
    if (!ch) return CHASSIS_MODE_DISABLED;
    return ch->state.mode;
}

/* =========================================================================
 * 5. 底盘控制API-输出设定
 * ========================================================================= */

void chassis_set_duty(chassis_t* ch,
                        int32_t duty_l, int32_t duty_r, int32_t duty_s)
{
    if (!ch) return;
    if (ch->state.mode != CHASSIS_MODE_DIRECT) return;

    motor_set_all(&ch->motor, duty_l, duty_r, duty_s);
}

void chassis_set_wheel_targets(chassis_t* ch, float speed_ms, float steer_deg)
{
    if (!ch) return;
    ch->cmd_wheel_speed = speed_ms;
    ch->cmd_steer_deg   = steer_deg;
}

void chassis_set_velocity(chassis_t* ch, float v_ms, float omega_rads)
{
    if (!ch) return;
    ch->cmd_v     = v_ms;
    ch->cmd_omega = omega_rads;
}

void chassis_set_nav_pose(chassis_t* ch, float x, float y, float theta, bool valid)
{
    if (!ch) return;
    ch->nav_x     = x;
    ch->nav_y     = y;
    ch->nav_theta = theta;
    ch->nav_valid = valid;
}

bool chassis_load_path(chassis_t* ch, const waypoint_t* points,
                       uint16_t count, bool cyclic)
{
    if (!ch) return false;
    return path_load(&ch->path, points, count, cyclic);
}

void chassis_get_speed_target(const chassis_t* ch, float* l_ms, float* r_ms)
{
    if (!ch) return;
    if (l_ms) *l_ms = ch->speed_ctrl.target[SPEED_CH_LEFT];
    if (r_ms) *r_ms = ch->speed_ctrl.target[SPEED_CH_RIGHT];
}

/* -------------------------------------------------------------------------
 *  在线下发 PID 增益
 *
 *  原来上位机通过 RCP 写进 remote.speed_kp / steer_kp 等字段就到此为止了 ——
 *  全工程没有任何代码把它们送到 speed_ctrl / steer_ctrl, 所以远端调参看起来
 *  成功 (RCP 有应答), 实际底盘一直用编译进去的默认增益。这是本函数存在的原因。
 *
 *  直接写 config 结构体而不是重新 init: init 会连带清掉积分项和误差历史,
 *  跑动中调参会让输出瞬间掉一截。
 * ------------------------------------------------------------------------- */
void chassis_set_pid_gains(chassis_t* ch,
                           float speed_kp, float speed_ki,
                           float steer_kp, float steer_kd)
{
    if (!ch) return;

    /* 负值 = 这一项不改 (增益本身没有负的物理意义) */
    if (speed_kp >= 0.0f) {
        ch->speed_ctrl.config[SPEED_CH_LEFT ].kp = speed_kp;
        ch->speed_ctrl.config[SPEED_CH_RIGHT].kp = speed_kp;
        ch->config.speed_cfg[SPEED_CH_LEFT ].kp = speed_kp;
        ch->config.speed_cfg[SPEED_CH_RIGHT].kp = speed_kp;
    }
    if (speed_ki >= 0.0f) {
        ch->speed_ctrl.config[SPEED_CH_LEFT ].ki = speed_ki;
        ch->speed_ctrl.config[SPEED_CH_RIGHT].ki = speed_ki;
        ch->config.speed_cfg[SPEED_CH_LEFT ].ki = speed_ki;
        ch->config.speed_cfg[SPEED_CH_RIGHT].ki = speed_ki;
    }

    if (steer_kp >= 0.0f) {
        ch->steer_ctrl.config.kp = steer_kp;
        ch->steer_ctrl.pid.kp    = steer_kp;   /* PID_t 自己存了一份 */
        ch->config.steer_cfg.kp  = steer_kp;
    }
    if (steer_kd >= 0.0f) {
        ch->steer_ctrl.config.kd = steer_kd;
        ch->steer_ctrl.pid.kd    = steer_kd;
        ch->config.steer_cfg.kd  = steer_kd;
    }
}

void chassis_get_pid_gains(const chassis_t* ch,
                           float* speed_kp, float* speed_ki,
                           float* steer_kp, float* steer_kd)
{
    if (!ch) return;
    if (speed_kp) *speed_kp = ch->speed_ctrl.config[SPEED_CH_LEFT].kp;
    if (speed_ki) *speed_ki = ch->speed_ctrl.config[SPEED_CH_LEFT].ki;
    if (steer_kp) *steer_kp = ch->steer_ctrl.config.kp;
    if (steer_kd) *steer_kd = ch->steer_ctrl.config.kd;
}

/* =========================================================================
 * 6. API — Periodic Tasks
 * ========================================================================= */

/**
 * chassis_measure — Read sensors, update odometry.
 *
 * Called at encoder read rate (e.g. 1 kHz).  Incremental encoders are
 * cleared each read, so raw values are deltas.  Forward kinematics
 * integrates these into the odometry accumulator.
 */
void chassis_measure(chassis_t* ch)
{
    encoder_phy_data_t  enc_phy;
    bicycle_odom_t    odom;

    if (!ch) return;

    /* ---- Read encoders --- */
    encoder_read(&ch->encoder);

    if (!encoder_get_phy(&ch->encoder, &enc_phy)) return;

    /* ---- Store in state ---- */
    ch->state.speed_left  = enc_phy.speed_left;
    ch->state.speed_right = enc_phy.speed_right;

    /* state.steer_angle 统一是 **路轮转角**。
     *
     * 绝对编码器装在电机轴上, enc_phy.angle_deg 是 *电机轴* 角度, 要除以传动比
     * 才是路轮角。这里做这次换算, 于是全工程凡是读 state.steer_angle 的地方
     * (遥测上报 / bicycle_forward / 诊断打印) 拿到的都是同一个域, 不会再混。
     *
     * 舵机 PID 反过来留在 *电机轴域* (它的增益是在那个域标定的), 所以在
     * chassis_control() 里喂 PID 之前会再换回电机轴域。见那里的说明。
     *
     * 实测 ACK_STEER_ROAD_PER_MOTOR = 0.375, 即电机轴 75° ↔ 路轮 28.125°。 */
    ch->state.steer_angle = enc_phy.angle_deg * ACK_STEER_ROAD_PER_MOTOR
                          * (3.14159265f / 180.0f);

    /* ---- Forward kinematics ---- */
    bicycle_forward(&ch->bike,
                      enc_phy.speed_left,
                      enc_phy.speed_right,
                      ch->state.steer_angle,
                      enc_phy.dt_s);

    /* ---- Sync odometry to state ---- */
    bicycle_get_odom(&ch->bike, &odom);
    ch->state.x     = odom.x;
    ch->state.y     = odom.y;
    ch->state.theta = odom.theta;
    ch->state.v     = odom.v;
    ch->state.omega = odom.omega;
}

/**
 * chassis_control .
 *
 * Called at control rate (e.g. 200-1000 Hz), after chassis_measure().
 */
void chassis_control(chassis_t* ch)
{
    /* 必须零初始化: CLOSED_LOOP 分支不走 bicycle_inverse(), 但函数末尾的
     * ch->last_steer_angle = bike_cmd.steer_angle 无条件读它 */
    bicycle_cmd_t     bike_cmd = {0};
    float               duty_l, duty_r;
    int32_t             duty_s;
    float               v_cmd = 0.0f, omega_cmd = 0.0f;
    float               dt;
    uint32_t            now_us;

    if (!ch) return;

    /* ---- Compute dt from system clock ---- */
    now_us = system_getval_us();
    if (ch->last_control_us == 0) {
        dt = 1.0f / ch->config.loop_rate_hz;       /* first call: use nominal */
    } else {
        dt = (float)(now_us - ch->last_control_us) * 1e-6f;
        if (dt <= 0.0f || dt > 0.2f) {
            dt = 1.0f / ch->config.loop_rate_hz;   /* sanity clamp */
        }
    }
    ch->last_control_us = now_us;

    /* ---- 失能状态，零输出---- */
    if (ch->state.mode == CHASSIS_MODE_DISABLED) {
        motor_set_all(&ch->motor, 0, 0, 0);   /* all stop; motor_output adds 5000 */
        motor_output(&ch->motor);
        return;
    }

    /* =================================================================
     * 模式-控制
     * ================================================================= */

    switch (ch->state.mode) {

    case CHASSIS_MODE_DIRECT:
        motor_output(&ch->motor);
        return;

    case CHASSIS_MODE_CLOSED_LOOP:
        /* 直接轮速 + 转向角闭环: 绕开逆运动学 */
        speed_set_targets(&ch->speed_ctrl,
                          ch->cmd_wheel_speed, ch->cmd_wheel_speed);
        steer_set_target(&ch->steer_ctrl, ch->cmd_steer_deg);
        break;

    case CHASSIS_MODE_VELOCITY:
        v_cmd     = ch->cmd_v;
        omega_cmd = ch->cmd_omega;
        break;

    case CHASSIS_MODE_AUTO:
        if (!ch->nav_valid) {
            /* 没有有效位姿就不跟踪 —— 宁可停住也不拿脏数据去打方向。
             * 常见原因: EKF 还没对准完, 或 seqlock 读重试超限。 */
            v_cmd     = 0.0f;
            omega_cmd = 0.0f;
        } else {
            /* 位姿用 EKF 的 (陀螺积分 + 各路融合), 不是 bicycle_get_odom()。
             * 轮式里程计的航向来自左右轮速差: 轮速量化 0.04 m/s ÷ 轮距 0.2 m
             * = 角速度量化 0.2 rad/s, 几秒就飘到没法看。 */
            bicycle_odom_t odom;
            bicycle_get_odom(&ch->bike, &odom);   /* 取 v/omega/distance */
            odom.x     = ch->nav_x;
            odom.y     = ch->nav_y;
            odom.theta = ch->nav_theta;

            path_update(&ch->path, &odom, ch->state.v, dt);
            path_get_command(&ch->path, &v_cmd, &omega_cmd);
            ch->state.path_progress = path_get_progress(&ch->path);
        }
        break;

    default:
        break;
    }

    if (ch->state.mode == CHASSIS_MODE_CLOSED_LOOP) {
        /* 闭环模式: 速度PID + 舵机PID (无逆解) */
        duty_l = speed_update(&ch->speed_ctrl, SPEED_CH_LEFT,
                              ch->state.speed_left, dt);
        duty_r = speed_update(&ch->speed_ctrl, SPEED_CH_RIGHT,
                              ch->state.speed_right, dt);
        /* 反馈换回电机轴域喂 PID (见 chassis_measure 的说明)。
         * cmd_steer_deg 来自遥控摇杆的原始量, 本来就当电机轴度数用, 不换算。 */
        duty_s = steer_update(&ch->steer_ctrl,
                              ch->state.steer_angle * 57.29578f / ACK_STEER_ROAD_PER_MOTOR);
    } else {
        /* 速度/自动模式: 逆解 + 速度PID + 舵机PID */
        bicycle_inverse(&ch->bike, v_cmd, omega_cmd, &bike_cmd);

        speed_set_targets(&ch->speed_ctrl, bike_cmd.speed_left, bike_cmd.speed_right);
        duty_l = speed_update(&ch->speed_ctrl, SPEED_CH_LEFT,
                              ch->state.speed_left, dt);
        duty_r = speed_update(&ch->speed_ctrl, SPEED_CH_RIGHT,
                              ch->state.speed_right, dt);

        /* ---- 舵机闭环的单位域 (这里曾经是个实打实的 bug) ----
         *
         * bike_cmd.steer_angle_deg 是 **路轮转角**;
         * 舵机 PID 的反馈来自绝对编码器, 是 **电机轴角度**;
         * PID 的增益 (kp=180 ticks/deg) 也是在电机轴域标定的。
         *
         * 改之前这里直接把路轮角当目标、电机轴角当反馈, 两个域混用。
         * PID 会一直调到 "电机轴角 == 指令路轮角", 结果是
         *     实际路轮转角 = 指令路轮转角 / 传动比
         * 也就是 **按传动比欠转向** —— 方向永远打不够, 横向偏差回不来。
         *
         * 现在把 PID 整体留在电机轴域: 目标和反馈都除以 (路轮/电机轴) 换进去,
         * 增益不用重标。实测比值 0.375, 所以换算系数是 1/0.375 = 2.667。
         *
         * 改之前实际路轮转角只有指令的 37.5% —— 方向永远打不够。 */
        steer_set_target(&ch->steer_ctrl,
                         bike_cmd.steer_angle_deg / ACK_STEER_ROAD_PER_MOTOR);
        duty_s = steer_update(&ch->steer_ctrl,
                              ch->state.steer_angle * 57.29578f / ACK_STEER_ROAD_PER_MOTOR);
    }

    motor_set_all(&ch->motor, (int32_t)duty_l, (int32_t)duty_r, (int32_t)duty_s);

    /* motor_set_all() 只写 motor 结构体, motor_output() 才写 PWM 硬件。
     * 这一行原来被注释掉了 —— CLOSED_LOOP / VELOCITY / AUTO 三种模式因此
     * 算完 PID 却从不输出, 车根本不动。
     * (DIRECT 模式在上面的 switch 里已经自己 motor_output() 并 return,
     *  它的占空比由同一控制周期内先调用的 chassis_set_duty() 写入。) */
    motor_output(&ch->motor);

    /* Store steering for rate limiting next cycle */
    ch->last_steer_angle = bike_cmd.steer_angle;
}

/* =========================================================================
 * 7. API — Telemetry
 * ========================================================================= */

void chassis_get_state(const chassis_t* ch, chassis_state_t* state)
{
    if (ch && state) *state = ch->state;
}

void chassis_get_wheel_odom(const chassis_t* ch, bicycle_wheel_odom_t* odom)
{
    if (ch && odom) {
        bicycle_get_wheel_odom(&ch->bike, odom);
    }
}
