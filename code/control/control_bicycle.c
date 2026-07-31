/**********************************************************************************************************************
 * \file control_bicycle.c
 * \brief 自行车模型运动学 — 后驱差速 + 前轮平行转向
 *
 * 关键公式:
 *
 *   逆解 (控制指令 → 执行器):
 *     R = v / ω                   转弯半径 [m]  (ω≈0 → δ=0, 直行)
 *     δ = atan(L / R)             前轮转向角 [rad]
 *     v_L = v - (W/2)·ω           左后轮线速度 [m/s]
 *     v_R = v + (W/2)·ω           右后轮线速度 [m/s]
 *
 *   正解 (轮速 → 里程计, 中点积分):
 *     v     = (v_L + v_R) / 2     前向速度
 *     ω     = (v_R - v_L) / W     角速度
 *     Δθ    = ω · dt              航向增量
 *     Δs    = v · dt              弧长增量
 *     θ_mid = θ + Δθ/2           中点航向
 *     Δx    = Δs · cos(θ_mid)     x 增量
 *     Δy    = Δs · sin(θ_mid)     y 增量
 *
 * 与阿克曼模型的区别:
 *   - 阿克曼: 内外侧前轮转角不同 (δ_i ≠ δ_o), 需计算等效转角
 *   - 自行车: 前轮平行, 转角相同, 等效转角 = 物理转角
 *   - 对后驱差速底盘, 逆解和正解公式完全相同
 *
 * \copyright BSD 3-Clause
 *********************************************************************************************************************/

#include "control_bicycle.h"
#include "control_kconfig.h"    /* BICYCLE_V_EPS_MS */
#include <math.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

/* =========================================================================
 * 1. 初始化
 * ========================================================================= */

bool bicycle_init(bicycle_t* b, const bicycle_config_t* config)
{
    if (!b || !config) return false;

    b->config = *config;
    memset(&b->odom, 0, sizeof(b->odom));
    b->prev_speed_l     = 0.0f;
    b->prev_speed_r     = 0.0f;
    b->odom_initialised = false;

    return true;
}

/* =========================================================================
 * 2. 逆运动学: (v_cmd, ω_cmd) → (轮速, 转向角)
 * ========================================================================= */

void bicycle_inverse(const bicycle_t* b, float v_cmd, float omega_cmd,
                     bicycle_cmd_t* cmd)
{
    float W, L, steer;

    if (!b || !cmd) return;

    W = b->config.track_width;  
    L = b->config.wheelbase;    

    /* 转向角: δ = atan(L / R) = atan(ω·L / v)
     *
     * 必须用 atanf 而不是 atan2f(L, R):
     *   atan2f(L, R) 在 R > 0 时确实等于 atan(L/R), 但 R < 0 (反向转弯) 时
     *   返回的是 (π/2, π) 区间的值 (接近 +180°), 而不是 atan(L/R) 的负值。
     *   结果是一个方向得到正确的小角度, 另一个方向得到接近 +π 的值并被
     *   bicycle_clamp_steer() 钳到 +最大转角 —— 两个方向都往同一侧打舵。
     *
     * atanf(ω·L / v) 的形式对倒车 (v < 0) 也自动正确: 符号随 v 翻转, 符合
     * 车辆运动学 (倒车时要打反舵才能得到同向的车体旋转)。
     *
     * v 取下限是为了避免近零速时除法炸掉。饱和到 ±π/2 再被钳到机械限位,
     * 物理含义是"以最小转弯半径转", 是近零速下的正确响应。 */
    if (fabsf(omega_cmd) < 1e-6f) {
        steer = 0.0f;                       /* 不要求转向 → 回中 */
    } else {
        float v_eff = v_cmd;
        if (v_eff >= 0.0f && v_eff <  BICYCLE_V_EPS_MS) v_eff =  BICYCLE_V_EPS_MS;
        if (v_eff <  0.0f && v_eff > -BICYCLE_V_EPS_MS) v_eff = -BICYCLE_V_EPS_MS;

        steer = atanf(omega_cmd * L / v_eff);
    }

    steer = bicycle_clamp_steer(b, steer);

    /* 后轮差速 */
    float half_W = 0.5f * W;
    cmd->speed_left     = v_cmd - half_W * omega_cmd;
    cmd->speed_right    = v_cmd + half_W * omega_cmd;

    cmd->steer_angle    = steer;
    cmd->steer_angle_deg = steer * 57.29578f;
}

/* =========================================================================
 * 3. 正运动学: 轮速 → 里程计更新
 * ========================================================================= */

void bicycle_forward(bicycle_t* b,
                     float speed_l_ms, float speed_r_ms,
                     float steer_angle_rad, float dt)
{
    float W, dtheta, ds, theta_mid;
    (void)steer_angle_rad;  /* 后轮差速模型不需要转向角 */

    if (!b || dt <= 0.0f) return;

    W = b->config.track_width;

    /* 首帧初始化: 存储当前轮速, 下一帧开始积分 */
    if (!b->odom_initialised) {
        b->prev_speed_l     = speed_l_ms;
        b->prev_speed_r     = speed_r_ms;
        b->odom_initialised = true;
        return;
    }

    /* 中点积分: 用前后两帧轮速均值, 比单帧欧拉更精确 */
    float vl_avg = 0.5f * (b->prev_speed_l + speed_l_ms);
    float vr_avg = 0.5f * (b->prev_speed_r + speed_r_ms);

    /* 符号约定 ω = (v_R - v_L)/W (CCW 为正), 必须与 bicycle_inverse() 的
     * v_L,R = v ∓ W/2·ω 严格互逆 —— 写成 (vl - vr) 会让里程计航向与实际转弯
     * 方向相反, 而位置/速度看起来仍然正常 (Δs 与符号无关), 所以实车跑一圈很
     * 难发现: MODE_AUTO 的位姿来自 EKF, bicycle_get_wheel_odom() 又只导出
     * 速度, 里程计的 θ/ω 在控制链路上没有消费者。改这一行前先确认头文件、
     * 本文件顶部公式和 bicycle_inverse() 三处一起改。 */
    dtheta = (vr_avg - vl_avg) * dt / W;          /* Δθ [rad] */
    ds     = (vl_avg + vr_avg) * 0.5f * dt;        /* Δs [m]   */

    theta_mid = b->odom.theta + 0.5f * dtheta;

    b->odom.x     += ds * cosf(theta_mid);
    b->odom.y     += ds * sinf(theta_mid);
    b->odom.theta += dtheta;

    /* 航向角归一化到 [-π, π] */
    while (b->odom.theta >  M_PI) b->odom.theta -= 2.0f * M_PI;
    while (b->odom.theta < -M_PI) b->odom.theta += 2.0f * M_PI;

    b->odom.v        = ds / dt;
    b->odom.omega    = dtheta / dt;
    b->odom.distance += fabsf(ds);

    b->prev_speed_l  = speed_l_ms;
    b->prev_speed_r  = speed_r_ms;
}

/* =========================================================================
 * 4. EKF 轮速里程计消息
 * ========================================================================= */

void bicycle_get_wheel_odom(const bicycle_t* b, bicycle_wheel_odom_t* odom)
{
    if (!b || !odom) return;

    odom->speed_ms = b->odom.v;
    odom->noise_ms = 0.05f + 0.05f * fabsf(odom->speed_ms);
}

/* =========================================================================
 * 5. 里程计访问
 * ========================================================================= */

void bicycle_get_odom(const bicycle_t* b, bicycle_odom_t* odom)
{
    if (b && odom) *odom = b->odom;
}

void bicycle_reset_odom(bicycle_t* b)
{
    if (!b) return;
    memset(&b->odom, 0, sizeof(b->odom));
    b->prev_speed_l     = 0.0f;
    b->prev_speed_r     = 0.0f;
    b->odom_initialised = false;
}

void bicycle_set_pose(bicycle_t* b, float x, float y, float theta)
{
    if (!b) return;
    b->odom.x     = x;
    b->odom.y     = y;
    b->odom.theta = theta;
    b->odom_initialised = true;
}

/* =========================================================================
 * 6. 转向辅助
 * ========================================================================= */

float bicycle_clamp_steer(const bicycle_t* b, float steer_rad)
{
    if (!b) return steer_rad;

    float limit = b->config.max_steer_angle;
    if (steer_rad >  limit) return  limit;
    if (steer_rad < -limit) return -limit;
    return steer_rad;
}
