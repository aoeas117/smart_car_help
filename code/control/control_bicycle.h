/**********************************************************************************************************************
 * \file control_bicycle.h
 * \brief 自行车模型运动学 — 逆解/正解 + 里程计 (后驱+前轮平行转向)
 *
 * 适用: 后轮差速驱动, 前轮平行转向 (非阿克曼). 前桥两个车轮转角相同.
 *
 * 模型:
 *             L (轴距)
 *        |<----------->|
 *   前轮  ●─────────────●  ← 平行转向, 转角同为 δ
 *         \           /
 *          \    ·    /     自行车等效: 单前轮在中心线, 转角 δ
 *           \       /
 *            \     /
 *             ●───●
 *   后轮       | W |        ← 差速驱动
 *
 *   转弯半径:  R = L / tan(δ)
 *   角速度:    ω = v / R = v · tan(δ) / L
 *
 * 逆运动学 (控制指令 → 执行器):
 *   (v_cmd, ω_cmd) → δ = atan(ω·L / v),  v_L,R = v ∓ W/2 · ω
 *
 * 正运动学 (轮速 → 里程计):
 *   v = (v_L + v_R)/2,  ω = (v_R - v_L)/W
 *   Δθ = ω·dt,  Δx = v·cos(θ+Δθ/2)·dt,  Δy = v·sin(θ+Δθ/2)·dt
 *
 * \copyright BSD 3-Clause
 *********************************************************************************************************************/

#ifndef CONTROL_BICYCLE_H_
#define CONTROL_BICYCLE_H_

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* =========================================================================
 * 1. 车辆几何参数
 * ========================================================================= */

typedef struct {
    float   wheelbase;              /* L: 轴距 (前后轴中心距)         [m] */
    float   track_width;            /* W: 后轮轮距                    [m] */
    float   wheel_radius;           /* r: 车轮有效滚动半径            [m] */
    float   max_steer_angle;        /* 机械转向限位                   [rad] */
    float   max_steer_rate;         /* 最大转向速率                   [rad/s] */
} bicycle_config_t;

/* =========================================================================
 * 2. 运动学指令 (逆解输出)
 * ========================================================================= */

typedef struct {
    float speed_left;               /* 左后轮目标线速度               [m/s] */
    float speed_right;              /* 右后轮目标线速度               [m/s] */
    float steer_angle;              /* 前轮转向角 (平行, 两侧相同)    [rad] */
    float steer_angle_deg;          /* 同上, 角度制                  [deg] */
} bicycle_cmd_t;

/* =========================================================================
 * 3. 里程计 (正解输出)
 * ========================================================================= */

typedef struct {
    float   x, y, theta;            /* NED 位姿: x=北[m], y=东[m], yaw[rad] */
    float   v;                      /* 前向速度                  [m/s]     */
    float   omega;                  /* 角速度 (NED yaw, CW+)     [rad/s]   */
    float   distance;               /* 累计行驶距离              [m]       */
} bicycle_odom_t;

/* =========================================================================
 * 4. 轮速里程计消息 (喂入 EKF)
 * ========================================================================= */

typedef struct {
    float   speed_ms;               /* 平均前向速度               [m/s] */
    float   noise_ms;               /* 1-σ 速度噪声               [m/s] */
} bicycle_wheel_odom_t;

/* =========================================================================
 * 5. 设备句柄
 * ========================================================================= */

typedef struct {
    bicycle_config_t  config;
    bicycle_odom_t    odom;               /* 累积里程计                    */

    /* ---- 内部状态 ---- */
    float             prev_speed_l;       /* 上一拍左轮速 (中点积分用)     */
    float             prev_speed_r;
    bool              odom_initialised;
} bicycle_t;

/* =========================================================================
 * 6. API
 * ========================================================================= */

bool bicycle_init(bicycle_t* b, const bicycle_config_t* config);

/**
 * @brief  逆运动学: (v_cmd, ω_cmd) → (speed_L, speed_R, steer_angle)
 *
 *   转弯半径 R = v / ω  (ω≈0 时直行, δ=0)
 *   转向角   δ = atan(L / R) = atan(ω·L / v)
 *   轮速差   v_L = v - W/2 · ω,  v_R = v + W/2 · ω
 */
void bicycle_inverse(const bicycle_t* b, float v_cmd, float omega_cmd,
                     bicycle_cmd_t* cmd);

/**
 * @brief  正运动学: 实测轮速 → 里程计更新
 *
 *   中点积分 (比欧拉精确):
 *     v     = (v_L_avg + v_R_avg) / 2
 *     ω     = (v_R_avg - v_L_avg) / W
 *     Δθ    = ω · dt
 *     Δs    = v · dt
 *     Δx    = Δs · cos(θ + Δθ/2)
 *     Δy    = Δs · sin(θ + Δθ/2)
 */
void bicycle_forward(bicycle_t* b,
                     float speed_l_ms, float speed_r_ms,
                     float steer_angle_rad, float dt);

/** 生成 EKF 轮速里程计消息 */
void bicycle_get_wheel_odom(const bicycle_t* b, bicycle_wheel_odom_t* odom);

/** 读取当前里程计位姿 */
void bicycle_get_odom(const bicycle_t* b, bicycle_odom_t* odom);

/** 重置里程计到原点 */
void bicycle_reset_odom(bicycle_t* b);

/** 设定位姿 */
void bicycle_set_pose(bicycle_t* b, float x, float y, float theta);

/** 机械限位钳位 */
float bicycle_clamp_steer(const bicycle_t* b, float steer_rad);

#ifdef __cplusplus
}
#endif

#endif /* CONTROL_BICYCLE_H_ */
