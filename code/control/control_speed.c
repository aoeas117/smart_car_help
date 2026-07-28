/**********************************************************************************************************************
 * \file control_speed.c
 * \brief 后轮速度控制器 — 增量式 PID + 前馈 + 加速度斜坡
 *
 * 增量式 PID 公式 (每个控制周期):
 *
 *   e[k]   = target - measured
 *   Δu_p   = Kp · (e[k] - e[k-1])
 *   Δu_i   = Ki · e[k] · dt
 *   Δu_d   = Kd · (e[k] - 2·e[k-1] + e[k-2]) / dt
 *   Δu_ff  = ff · (target - target_prev)
 *   Δu     = Δu_p + Δu_i + Δu_d + Δu_ff
 *
 *   u_raw  = u[k-1] + Δu                         ← 增量叠加
 *   u      = u_prev + clamp(u_raw - u_prev, ±accel_limit·dt)  ← 加速度斜坡
 *   u      = clamp(u, ±output_limit)              ← 输出限幅
 *   u[k]   = u                                    ← 保存以供下一拍
 *
 * 与位置式 PID 的核心差异:
 *   1. 无积分累加器 — 抗饱和天然
 *   2. speed_reset() 不清零输出 — 模式切换无冲击
 *   3. speed_hard_reset() 清零输出 — 急停时使用
 *
 * \copyright BSD 3-Clause
 *********************************************************************************************************************/

#include "control_speed.h"
#include <math.h>
#include <string.h>

/* =========================================================================
 * 1. Default Configuration
 * ========================================================================= */

static const speed_config_t kDefaultConfig = {
    .kp          = 0.0f,
    .ki          = 0.0f,
    .kd          = 0.0f,
    .ff_gain     = 0.0f,
    .output_limit = 5000.0f,
    .accel_limit  = 25000.0f,      /* 全量程 ~0.2s */
    .deadzone     = 0.01f,         /* 1 cm/s */
};

/* =========================================================================
 * 2. Initialisation
 * ========================================================================= */

bool speed_controller_init(speed_controller_t* ctrl,
                           const speed_config_t* config)
{
    uint8_t i;
    if (!ctrl) return false;

    memset(ctrl, 0, sizeof(*ctrl));

    for (i = 0; i < SPEED_CH_MAX; i++) {
        ctrl->config[i] = (config != NULL) ? config[i] : kDefaultConfig;
    }

    return true;
}

/* =========================================================================
 * 3. Target Setting
 * ========================================================================= */

void speed_set_target(speed_controller_t* ctrl, speed_channel_t ch,
                      float speed_ms)
{
    if (!ctrl || ch >= SPEED_CH_MAX) return;
    ctrl->target[ch] = speed_ms;
}

void speed_set_targets(speed_controller_t* ctrl,
                       float speed_l_ms, float speed_r_ms)
{
    speed_set_target(ctrl, SPEED_CH_LEFT,  speed_l_ms);
    speed_set_target(ctrl, SPEED_CH_RIGHT, speed_r_ms);
}

/* =========================================================================
 * 4. speed_update — 增量式 PID 主控制迭代
 * ========================================================================= */

float speed_update(speed_controller_t* ctrl, speed_channel_t ch,
                   float measured_ms, float dt)
{
    float error, u_raw, u_limited, delta, max_delta;
    float du_p, du_i, du_d, du_ff, du;
    const speed_config_t*   cfg;
    speed_pid_state_t*      st;

    if (!ctrl || ch >= SPEED_CH_MAX || dt <= 0.0f) return 0.0f;

    cfg = &ctrl->config[ch];
    st  = &ctrl->state[ch];

    ctrl->feedback[ch] = measured_ms;

    /* ---- 1. 死区，抑制抖动（范围取车体晃动下编码器噪声） ---- */
    error = ctrl->target[ch] - measured_ms;
    if (fabsf(error) < cfg->deadzone) {
        error = 0.0f;
    }

    /* ---- 2. 增量式 PID: 计算 Δu ---- */

    /* 比例: Kp · Δe */
    du_p = cfg->kp * (error - st->error_prev);

    /* 积分: Ki · e[k] · dt  (注意: 是当前误差, 不是累积误差) */
    du_i = cfg->ki * error * dt;

    /* 微分: Kd · (e[k] - 2·e[k-1] + e[k-2]) / dt */
    if (dt > 1e-6f) {
        du_d = cfg->kd * (error - 2.0f * st->error_prev + st->error_prev2) / dt;
    } else {
        du_d = 0.0f;
    }

    /* 前馈: ff · Δtarget  +  friction_ff · sign(target) */
    du_ff  = cfg->ff_gain * (ctrl->target[ch] - st->target_prev);
    du_ff += (ctrl->target[ch] > cfg->deadzone)  ?  cfg->friction_ff * dt
           : (ctrl->target[ch] < -cfg->deadzone) ? -cfg->friction_ff * dt
           : 0.0f;

    du = du_p + du_i + du_d + du_ff;

    /* ---- 3. 增量叠加: u_raw = u[k-1] + Δu ---- */
    u_raw = st->output + du;

    /* ---- 4. 加速度斜坡: accel_limit > 0 时启用, ≤ 0 则跳过 ---- */
    if (cfg->accel_limit > 0.0f) {
        delta     = u_raw - st->output_prev;
        max_delta = cfg->accel_limit * dt;
        if (delta >  max_delta) delta =  max_delta;
        if (delta < -max_delta) delta = -max_delta;
        u_limited = st->output_prev + delta;
    } else {
        u_limited = u_raw;
    }

    /* ---- 5. 输出限幅 ---- */
    if (u_limited >  cfg->output_limit)  u_limited =  cfg->output_limit;
    if (u_limited < -cfg->output_limit)  u_limited = -cfg->output_limit;

    /* ---- 5b. 输出死区补偿: 有期望但输出低于电机启动阈值 → 抬到阈值 ----
     *  电机有静摩擦死区 (如 <800 ticks 不转). 当 target≠0 且
     *  |output| < min_output 时, 强制抬到 ±min_output, 确保电机启动.
     *  当 target=0 时不补偿 → 允许自然停下.                         */
    if (cfg->min_output > 0.0f && fabsf(ctrl->target[ch]) > cfg->deadzone) {
        if      (u_limited > 0.0f && u_limited <  cfg->min_output) u_limited =  cfg->min_output;
        else if (u_limited < 0.0f && u_limited > -cfg->min_output) u_limited = -cfg->min_output;
    }

    /* ---- 6. 保存状态 ---- */
    st->error_prev2  = st->error_prev;
    st->error_prev   = error;
    st->error        = error;
    st->target_prev  = ctrl->target[ch];
    st->output_prev  = u_limited;
    st->output       = u_limited;

    return u_limited;
}

/* =========================================================================
 * 5. Reset
 *
 *    speed_reset:        软复位 — 清误差历史, 保留输出 (无冲击切换)
 *    speed_hard_reset:   硬复位 — 清误差历史 + 清零输出 (急停)
 * ========================================================================= */

void speed_reset(speed_controller_t* ctrl, speed_channel_t ch)
{
    speed_pid_state_t* st;

    if (!ctrl || ch >= SPEED_CH_MAX) return;
    st = &ctrl->state[ch];

    /* 仅清零误差历史, 保留输出值 → 下一拍从当前 PWM 平滑过渡 */
    st->error       = 0.0f;
    st->error_prev  = 0.0f;
    st->error_prev2 = 0.0f;
    st->target_prev = 0.0f;
    /* st->output 和 st->output_prev 保持不变! */
}

void speed_reset_all(speed_controller_t* ctrl)
{
    speed_reset(ctrl, SPEED_CH_LEFT);
    speed_reset(ctrl, SPEED_CH_RIGHT);
}

void speed_hard_reset(speed_controller_t* ctrl, speed_channel_t ch)
{
    speed_pid_state_t* st;

    if (!ctrl || ch >= SPEED_CH_MAX) return;
    st = &ctrl->state[ch];

    st->error       = 0.0f;
    st->error_prev  = 0.0f;
    st->error_prev2 = 0.0f;
    st->target_prev = 0.0f;
    st->output      = 0.0f;
    st->output_prev = 0.0f;
}

void speed_hard_reset_all(speed_controller_t* ctrl)
{
    speed_hard_reset(ctrl, SPEED_CH_LEFT);
    speed_hard_reset(ctrl, SPEED_CH_RIGHT);
}

/* =========================================================================
 * 6. Query
 * ========================================================================= */

float speed_get_output(const speed_controller_t* ctrl, speed_channel_t ch)
{
    if (!ctrl || ch >= SPEED_CH_MAX) return 0.0f;
    return ctrl->state[ch].output;
}
