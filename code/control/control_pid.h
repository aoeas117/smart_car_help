/**********************************************************************************************************************
 * \file control_pid.h
 * \brief Position-form PID controller with anti-windup and derivative filtering.
 *
 * Features:
 *   - Position-form PID:  u = Kp路e + Ki路鈭玡路dt + Kd路螖e
 *   - Variable-speed integration (error-dependent integral gain)
 *   - Integral clamping (anti-windup)
 *   - Derivative low-pass filter (reduces noise amplification)
 *   - Output limiting
 *
 * Usage:
 *   PID_t pid;
 *   PID_Init(&pid, 100.0f, 10.0f, 0.0f, 5000.0f, 1500.0f);
 *   while (1) {
 *       float u = PID_Update(&pid, setpoint, measurement);
 *       pwm_set(u);
 *   }
 *
 * \copyright BSD 3-Clause
 *********************************************************************************************************************/

#ifndef CONTROL_PID_H_
#define CONTROL_PID_H_

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* =========================================================================
 * 1. PID Handle
 * ========================================================================= */

typedef struct {
    /* ---- Gains ---- */
    float   kp, ki, kd;

    /* ---- Error state ---- */
    float   error;             /* Current error  (setpoint - measurement)   */
    float   error_prev;        /* Previous error                            */
    float   error_delta;       /* Error delta   (for derivative term)       */

    /* ---- Integral ---- */
    float   integral;          /* Accumulated integral                      */
    float   integral_limit;    /* Integral clamp  (卤limit)                  */
    float   integral_err_a;    /* Variable-speed: full-integration zone     */
    float   integral_err_b;    /* Variable-speed: decay zone width          */

    /* ---- Derivative filter (1st-order low-pass) ---- */
    float   deriv;             /* Filtered derivative                       */
    float   deriv_prev;        /* Previous filtered derivative              */
    float   deriv_alpha;       /* Filter coefficient (0=off, 0.7~0.9 typ)  */

    /* ---- Output ---- */
    float   output;            /* Last computed output                      */
    float   output_limit;      /* Output clamp  (卤limit)                   */
} PID_t;

/* =========================================================================
 * 2. API
 * ========================================================================= */

/**
 * @brief  Initialise a PID controller.
 *
 * @param  pid         PID handle (caller-allocated)
 * @param  kp          Proportional gain
 * @param  ki          Integral gain
 * @param  kd          Derivative gain
 * @param  output_lim  Output clamp limit (absolute value, 0=no limit)
 * @param  integ_lim   Integral clamp limit (absolute value, 0=no limit)
 */
void PID_Init(PID_t* pid, float kp, float ki, float kd,
              float output_lim, float integ_lim);

/**
 * @brief  Run one PID iteration (position form).
 *
 * @param  pid          PID handle
 * @param  setpoint     Desired value
 * @param  measurement  Current measured value
 * @return Control output (clamped to 卤output_limit)
 */
float PID_Update(PID_t* pid, float setpoint, float measurement);

/**
 * @brief  Update output and integral limits at runtime.
 */
void PID_SetLimits(PID_t* pid, float output_lim, float integ_lim);

/**
 * @brief  Configure variable-speed integration.
 *
 * When |error| <= err_a:        full integral accumulation
 * When |error| <= err_a+err_b:  linearly decaying integral
 * When |error| >  err_a+err_b:  integral frozen (zero accumulation)
 *
 * Set both to 0 to disable.
 */
void PID_SetIntegralZone(PID_t* pid, float err_a, float err_b);

/**
 * @brief  Configure derivative low-pass filter.
 * @param  alpha  0 = no filter,  0.7~0.9 = typical.
 *                y[n] = 伪路y[n-1] + (1-伪)路x[n]
 */
void PID_SetDerivFilter(PID_t* pid, float alpha);

/**
 * @brief  Reset integrator and derivative state (e.g. on mode switch).
 */
void PID_Reset(PID_t* pid);

#ifdef __cplusplus
}
#endif

#endif /* CONTROL_PID_H_ */
