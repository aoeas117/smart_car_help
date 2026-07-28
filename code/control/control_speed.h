/**********************************************************************************************************************
 * \file control_speed.h
 * \brief 后轮速度闭环控制器 — 增量式 PID + 前馈
 *
 * 增量式 PID 公式:
 *   Δu = Kp·(e[k] - e[k-1])          比例: 误差变化
 *      + Ki·e[k]·dt                   积分: 当前误差
 *      + Kd·(e[k] - 2·e[k-1] + e[k-2]) / dt   微分: 误差加速度
 *      + ff·(target[k] - target[k-1])  前馈: 目标变化
 *
 *   u[k] = clamp(u[k-1] + Δu, ±output_limit)
 *
 * 与位置式对比:
 *   - 无积分累加器, 天然抗饱和
 *   - 复位时不清零输出 → 模式切换无冲击
 *   - 输出限幅后自动退饱和, 无需额外反计算逻辑
 *
 * \copyright BSD 3-Clause
 *********************************************************************************************************************/

#ifndef CONTROL_SPEED_H_
#define CONTROL_SPEED_H_

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* =========================================================================
 * 1. Channel Selection
 * ========================================================================= */

typedef enum {
    SPEED_CH_LEFT   = 0,
    SPEED_CH_RIGHT  = 1,
    SPEED_CH_MAX    = 2,
} speed_channel_t;

/* =========================================================================
 * 2. Per-Channel Configuration
 * ========================================================================= */

typedef struct {
    float   kp, ki, kd;            /* PID 增益                         */
    float   ff_gain;               /* 前馈增益 [ticks per m/s]          */
    float   friction_ff;           /* 摩擦前馈 [ticks] 克服静摩擦       */
    float   min_output;            /* 最小有效输出 [ticks] 死区补偿     */
    float   output_limit;          /* 输出限幅 [ticks]                  */
    float   accel_limit;           /* 加速度限制 [ticks/s²]             */
    float   deadzone;              /* 误差死区 [m/s]                    */
} speed_config_t;

/* =========================================================================
 * 3. Per-Channel State (增量式 PID 仅需存储误差历史 + 当前输出)
 * ========================================================================= */

typedef struct {
    float   error;                 /* e[k]   当前误差                    */
    float   error_prev;            /* e[k-1] 上一拍误差                  */
    float   error_prev2;           /* e[k-2] 上两拍误差 (微分用)         */
    float   target_prev;           /* 上一拍目标值 (前馈用)              */
    float   output;                /* 当前输出 u[k]                      */
    float   output_prev;           /* 上一拍输出 (加速度斜坡用)           */
} speed_pid_state_t;

/* =========================================================================
 * 4. Device Handle
 * ========================================================================= */

typedef struct {
    speed_config_t    config[SPEED_CH_MAX];
    speed_pid_state_t state[SPEED_CH_MAX];
    float             target[SPEED_CH_MAX];
    float             feedback[SPEED_CH_MAX];
} speed_controller_t;

/* =========================================================================
 * 5. API
 * ========================================================================= */

bool speed_controller_init(speed_controller_t* ctrl,
                           const speed_config_t* config);

void speed_set_target(  speed_controller_t* ctrl, speed_channel_t ch, float speed_ms);
void speed_set_targets( speed_controller_t* ctrl, float speed_l_ms,   float speed_r_ms);

/**
 * @brief  增量式 PID 更新
 * @param  measured_ms  当前实测轮速 [m/s]
 * @param  dt           控制周期 [s]
 * @return PWM 占空比 [ticks]
 */
float speed_update(speed_controller_t* ctrl, speed_channel_t ch,
                   float measured_ms, float dt);

/** 复位: 仅清零误差历史, 保留当前输出 (无冲击切换) */
void speed_reset(speed_controller_t* ctrl, speed_channel_t ch);
void speed_reset_all(speed_controller_t* ctrl);

/** 硬复位: 清零输出 + 误差历史 (急停用) */
void speed_hard_reset(speed_controller_t* ctrl, speed_channel_t ch);
void speed_hard_reset_all(speed_controller_t* ctrl);

float speed_get_output(const speed_controller_t* ctrl, speed_channel_t ch);

#ifdef __cplusplus
}
#endif

#endif /* CONTROL_SPEED_H_ */
