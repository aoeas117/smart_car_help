/**********************************************************************************************************************
 * \file control_remote.h
 * \brief 遥控接收 + 控制量映射 — 所有模式的控制量统一由此模块输出
 *
 * remote_s 包含所有应用模式需要的控制量:
 *   RAW_REMOTE:   duty_l, duty_r, duty_s     (PWM ticks)
 *   CLOSE_REMOTE: speed_ms, steer_deg        (轮速 + 舵角)
 *   STATE_REMOTE: v_cmd, omega_cmd           (自行车模型)
 *
 * remote_task() 在每个控制周期根据 g_app_mode 统一计算全部字段,
 * control_isr_ctrl() 直接取用, 不再做中转映射.
 *
 * \copyright BSD 3-Clause
 *********************************************************************************************************************/

#ifndef CONTROL_REMOTE_H_
#define CONTROL_REMOTE_H_

#include <stdint.h>
#include "control_common.h"

/* =========================================================================
 * 1. 统一控制量
 * ========================================================================= */

typedef struct {
    
    int16_t rc_throttle;  /* ANO 遥控通道: 油门 */
    int16_t rc_steer;     /* ANO 遥控通道: 舵机 */

    /* RAW_REMOTE: RC throttle/steer → PWM 占空比 */
    int32_t duty_l, duty_r, duty_s;

    /* CLOSE_REMOTE: RC throttle/steer → 轮速 + 舵角 */
    float   speed_ms;
    float   steer_deg;

    /* STATE_REMOTE: RC throttle/steer → 自行车模型 (v, ω) */
    float   v_cmd;
    float   omega_cmd;

    /* PID Parameters */
    float   speed_kp;
    float   speed_ki;
    float   steer_kp;
    float   steer_kd;

} remote_s;

extern remote_s remote;


/* =========================================================================
 * 2. API
 * ========================================================================= */

void remote_init(void);
void remote_callback(void);     /* UART RX ISR 中调用 */
void remote_task(void);         /* 200Hz 主循环: 填充 remote 控制量 */
void remote_print_diag(void);   /* ~1Hz 诊断输出 */

#endif /* CONTROL_REMOTE_H_ */
