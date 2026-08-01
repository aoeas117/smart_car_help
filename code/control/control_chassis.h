/**********************************************************************************************************************
 * \file control_chassis.h
 * \brief Chassis-level motion orchestrator for 4-wheel Ackermann vehicle.
 *
 * Owns and coordinates all motion-control sub-modules:
 *   control_motor      — PWM output
 *   control_encoder    — sensor acquisition
 *   control_speed      — per-wheel speed PID (incremental-style)
 *   control_steer      — steering angle position PID
 *   control_ackermann  — kinematics + odometry
 *   control_path       — waypoint tracking
 *
 * This is the SINGLE motion interface that application code should call.
 * Modes:  DISABLED → DIRECT → VELOCITY → AUTO
 *
 * Dependencies:  control_motor, control_encoder, control_speed,
 *                control_ackermann, control_path
 *
 * \copyright BSD 3-Clause
 *********************************************************************************************************************/

#ifndef CONTROL_CHASSIS_H_
#define CONTROL_CHASSIS_H_

#include <stdint.h>
#include <stdbool.h>
#include "control_motor.h"
#include "control_encoder.h"
#include "control_speed.h"
#include "control_bicycle.h"
#include "control_path.h"
#include "control_steer.h"

#ifdef __cplusplus
extern "C" {
#endif

/* =========================================================================
 * 1. Chassis Mode
 * ========================================================================= */

typedef enum {
    CHASSIS_MODE_DISABLED    = 0,       /* E-Stop / power-off              */
    CHASSIS_MODE_DIRECT      = 1,       /* Raw PWM pass-through (debug)    */
    CHASSIS_MODE_CLOSED_LOOP = 2,       /* (wheel_speed, steer_angle) PID  */
    CHASSIS_MODE_VELOCITY    = 3,       /* (v,ω) + inverse kinematics + PID */
    CHASSIS_MODE_AUTO        = 4,       /* Waypoint path tracking          */
} chassis_mode_t;

/* =========================================================================
 * 2. Chassis State (read-only telemetry)
 * ========================================================================= */

typedef struct {
    float           x, y, theta;        /* Odometry pose    [m, m, rad]    */
    float           v, omega;           /* Current speed    [m/s, rad/s]   */
    float           speed_left;         /* Left  wheel speed   [m/s]       */
    float           speed_right;        /* Right wheel speed   [m/s]       */
    float           steer_angle;        /* Steering angle      [rad]        */
    chassis_mode_t  mode;               /* Active mode                       */
    bool            estop;              /* Emergency stop active             */
    float           path_progress;      /* Path completion ratio [0,1]       */
} chassis_state_t;

/* =========================================================================
 * 3. Configuration
 * ========================================================================= */

typedef struct {
    /* ---- Sub-module configs ---- */
    bicycle_config_t    bike_cfg;
    speed_config_t      speed_cfg[SPEED_CH_MAX];
    steer_config_t      steer_cfg;
    path_config_t       path_cfg;

    float               loop_rate_hz;           /* Nominal control rate [Hz]   */
} chassis_config_t;

/* =========================================================================
 * 4. Device Handle
 * ========================================================================= */

typedef struct {
    /* ---- Sub-modules ---- */
    motor_t             motor;
    encoder_t           encoder;
    speed_controller_t  speed_ctrl;
    steer_controller_t  steer_ctrl;
    bicycle_t           bike;
    path_planner_t      path;

    /* ---- State ---- */
    chassis_state_t     state;
    chassis_config_t    config;

    /* ---- Velocity setpoint (for VELOCITY mode) ---- */
    float               cmd_v, cmd_omega;

    /* ---- Wheel targets (for CLOSED_LOOP mode) ---- */
    float               cmd_wheel_speed;     /* target forward speed [m/s]    */
    float               cmd_steer_deg;       /* target steer angle  [deg]     */

    /* ---- 导航位姿 (AUTO 模式用, NED: x=北, y=东, θ=yaw CW+) ----
     *  来自 EKF (CPU1 发布), 不是轮式里程计 —— 差速算出的航向量化误差高达
     *  0.2 rad/s, 几秒就飘, 不能用来跟踪路径。见 chassis_set_nav_pose()。 */
    float               nav_x, nav_y, nav_theta;
    bool                nav_valid;

    /* ---- Internal timing ---- */
    float               last_steer_angle;       /* for rate limiting */
    uint32_t            last_control_us;        /* timestamp of last control call [us] */
} chassis_t;

/* =========================================================================
 * 5. API — Lifecycle
 * ========================================================================= */

/**
 * @brief  Initialise the entire chassis control subsystem.
 * @param  ch      Device handle (caller-allocated, typically a global)
 * @param  config  Configuration (NULL = use defaults from kconfig)
 * @return true on success
 */
bool chassis_init(chassis_t* ch, const chassis_config_t* config);

/**
 * @brief  Emergency stop — zero all outputs, disable motors, enter DISABLED.
 *
 * 置 state.estop 闩锁。闩锁生效期间 chassis_set_mode() 会拒绝任何
 * 非 DISABLED 的模式请求, 所以急停不会被后续控制周期覆盖。
 * 解除用 chassis_clear_estop() (轻量) 或 chassis_reset() (连里程计一起清)。
 */
void chassis_estop(chassis_t* ch);

/**
 * @brief  仅解除急停闩锁, 保留里程计/路径/PID 状态。
 */
void chassis_clear_estop(chassis_t* ch);

/**
 * @brief  Reset chassis to a known state (clear odometry, reset PID).
 */
void chassis_reset(chassis_t* ch);

/* =========================================================================
 * 6. API — Mode Control
 * ========================================================================= */

void chassis_set_mode(chassis_t* ch, chassis_mode_t mode);

chassis_mode_t chassis_get_mode(const chassis_t* ch);

/* =========================================================================
 * 7. API — Motion Commands (application → chassis)
 * ========================================================================= */

/**
 * @brief  DIRECT mode: set raw PWM duty for all three motor channels.
 *         Silently ignored if chassis is not in CHASSIS_MODE_DIRECT.
 */
void chassis_set_duty(chassis_t* ch,
                      int32_t duty_l, int32_t duty_r, int32_t duty_s);

/**
 * @brief  CLOSED_LOOP mode: direct wheel speed + steering angle targets.
 */
void chassis_set_wheel_targets(chassis_t* ch, float speed_ms, float steer_deg);

/**
 * @brief  VELOCITY mode: (v, ω) velocity command (inverse kinematics).
 */
void chassis_set_velocity(chassis_t* ch, float v_ms, float omega_rads);

/**
 * @brief  喂入导航位姿 (AUTO 模式的位置来源)。
 *
 * 必须在每个控制周期调用 chassis_control() *之前* 更新, 由 CPU0 从
 * nav_pose_get() 取得。坐标系: 平面 NED (x=北, y=东, theta=NED yaw CW 正)。
 *
 * valid=false 时 AUTO 模式会输出零速度并保持不动 —— 宁可停住, 也不拿
 * 无效位姿去跟踪路径。
 */
void chassis_set_nav_pose(chassis_t* ch, float x, float y, float theta, bool valid);

/**
 * @brief  AUTO mode: load waypoints and begin tracking.
 *
 * points 只被保存指针, 不拷贝 —— 必须是 static / 全局存储, 详见
 * control_path.h 中 path_load() 的说明。
 *
 * @return true if path loaded successfully
 */
bool chassis_load_path(chassis_t* ch, const waypoint_t* points,
                       uint16_t count, bool cyclic);

/**
 * @brief  Get speed target currently active.
 */
void chassis_get_speed_target(const chassis_t* ch,
                              float* l_ms, float* r_ms);

/**
 * @brief  在线下发 PID 增益 (上位机/遥控端调参用)。
 *
 * 只改增益, **不** 复位积分项和误差历史 —— 跑动中改增益如果顺手清了积分,
 * 输出会瞬间掉一截, 车会顿一下。
 *
 * 左右轮用同一组速度增益 (本车两个后轮对称, 分开调没有意义, 而且遥控端
 * 只有一组参数通道)。传 <0 的值表示"这一项不改"。
 *
 * @param speed_kp/speed_ki  速度环增益 [ticks per (m/s)]
 * @param steer_kp/steer_kd  舵机环增益 [ticks per deg]
 */
void chassis_set_pid_gains(chassis_t* ch,
                           float speed_kp, float speed_ki,
                           float steer_kp, float steer_kd);

/** 读回当前生效的 PID 增益 (供遥控端回读确认)。 */
void chassis_get_pid_gains(const chassis_t* ch,
                           float* speed_kp, float* speed_ki,
                           float* steer_kp, float* steer_kd);

/* =========================================================================
 * 8. API — Periodic Tasks (called from main loop / ISR)
 * ========================================================================= */

/**
 * @brief  Sensor acquisition step — read encoders, update odometry.
 *         Call at encoder read rate (e.g. 1 kHz).
 */
void chassis_measure(chassis_t* ch);

/**
 * @brief  Control step — compute PID, run kinematics, write PWM.
 *         Call at control rate (e.g. 200-1000 Hz), after chassis_measure().
 */
void chassis_control(chassis_t* ch);

/**
 * @brief  Telemetry snapshot — get current chassis state.
 *         Call at telemetry rate (e.g. 50 Hz).
 */
void chassis_get_state(const chassis_t* ch, chassis_state_t* state);

/**
 * @brief  Build wheel odometry data for EKF fusion.
 *         Call at odometry rate (e.g. 50-100 Hz).
 */
void chassis_get_wheel_odom(const chassis_t* ch, bicycle_wheel_odom_t* odom);

#ifdef __cplusplus
}
#endif

#endif /* CONTROL_CHASSIS_H_ */
