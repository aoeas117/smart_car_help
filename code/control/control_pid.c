/**********************************************************************************************************************
 * \file control_pid.c
 * \brief Position-form PID controller implementation.
 *
 * PID formula:
 *   u = Kp·e  +  Ki·∫e  +  Kd·Δe
 *
 * Where:
 *   e  = setpoint - measurement
 *   Δe = e[k] - e[k-1]    (change in error per sample)
 *
 * Features:
 *   - Variable-speed integration: reduces integral windup on large errors
 *   - Derivative low-pass filter: suppresses measurement noise
 *   - Output & integral clamping: hard limits for safety
 *
 * \copyright BSD 3-Clause
 *********************************************************************************************************************/

#include "control_pid.h"
#include <math.h>
#include <string.h>

/* =========================================================================
 * 1. PID_Init
 * ========================================================================= */

void PID_Init(PID_t* pid, float kp, float ki, float kd,
              float output_lim, float integ_lim)
{
    if (!pid) return;

    memset(pid, 0, sizeof(PID_t));

    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;

    pid->output_limit  = output_lim;

    /* integral_limit is the clamp on the accumulated integral term (not on Ki·∫e).
     * A common starting point:  integ_lim = 0.3 × output_lim / Ki  (if Ki > 0). */
    if (ki > 0.0f) {
        pid->integral_limit = integ_lim / ki;
    } else {
        pid->integral_limit = 0.0f;
    }
}

/* =========================================================================
 * 2. PID_SetLimits
 * ========================================================================= */

void PID_SetLimits(PID_t* pid, float output_lim, float integ_lim)
{
    if (!pid) return;

    pid->output_limit = output_lim;

    if (pid->ki > 0.0f) {
        pid->integral_limit = integ_lim / pid->ki;
    } else {
        pid->integral_limit = 0.0f;
    }
}

/* =========================================================================
 * 3. PID_SetIntegralZone
 * ========================================================================= */

void PID_SetIntegralZone(PID_t* pid, float err_a, float err_b)
{
    if (!pid) return;
    pid->integral_err_a = err_a;
    pid->integral_err_b = err_b;
}

/* =========================================================================
 * 4. PID_SetDerivFilter
 * ========================================================================= */

void PID_SetDerivFilter(PID_t* pid, float alpha)
{
    if (!pid) return;
    if (alpha < 0.0f) alpha = 0.0f;
    if (alpha > 1.0f) alpha = 1.0f;
    pid->deriv_alpha = alpha;
}

/* =========================================================================
 * 5. PID_Reset
 * ========================================================================= */

void PID_Reset(PID_t* pid)
{
    if (!pid) return;
    pid->integral   = 0.0f;
    pid->deriv      = 0.0f;
    pid->deriv_prev = 0.0f;
    pid->error_prev = 0.0f;
    pid->output     = 0.0f;
}

/* =========================================================================
 * 6. PID_Update — main control iteration
 * ========================================================================= */

float PID_Update(PID_t* pid, float setpoint, float measurement)
{
    float abs_error;
    float integral_increment;
    float deriv_raw;
    float output_raw;

    if (!pid) return 0.0f;

    /* ---- 1. Error ---- */
    pid->error_prev = pid->error;
    pid->error      = setpoint - measurement;
    abs_error       = fabsf(pid->error);

    /* ---- 2. Error delta (raw derivative: Δe per sample) ---- */
    pid->error_delta = pid->error - pid->error_prev;

    /* =================================================================
     * 3. Integral — variable-speed accumulation
     *
     * Zone A (|e| <= err_a):         full integral
     * Zone B (|e| <= err_a+err_b):   linearly decaying integral
     * Zone C (|e| >  err_a+err_b):   integral frozen (= 0 increment)
     * ================================================================= */
    integral_increment = pid->error;   /* default: full error */

    if (pid->integral_err_a > 0.0f || pid->integral_err_b > 0.0f) {

        if (abs_error <= pid->integral_err_a) {
            /* Zone A: full integral */
            integral_increment = pid->error;

        } else if (abs_error <= (pid->integral_err_a + pid->integral_err_b)) {
            /* Zone B: linearly decaying — weight from 1.0 → 0.0 */
            float zone_b_width = pid->integral_err_b;
            if (zone_b_width > 0.0f) {
                float excess = abs_error - pid->integral_err_a;
                float weight = (zone_b_width - excess) / zone_b_width;
                integral_increment = pid->error * weight;
            } else {
                integral_increment = 0.0f;
            }

        } else {
            /* Zone C: integral frozen */
            integral_increment = 0.0f;
        }
    }

    /* ---- Accumulate with clamping ---- */
    if (pid->integral_limit > 0.0f) {
        pid->integral += integral_increment;

        if (pid->integral >  pid->integral_limit)
            pid->integral =  pid->integral_limit;
        if (pid->integral < -pid->integral_limit)
            pid->integral = -pid->integral_limit;
    }

    /* =================================================================
     * 4. Derivative — with 1st-order low-pass filter
     *
     * Raw:     d_raw = error_delta  (Δe per sample)
     * Filter:  d = α·d_prev + (1-α)·d_raw
     * ================================================================= */
    deriv_raw = pid->error_delta;

    if (pid->deriv_alpha > 0.0f) {
        pid->deriv = pid->deriv_alpha * pid->deriv_prev
                   + (1.0f - pid->deriv_alpha) * deriv_raw;
        pid->deriv_prev = pid->deriv;
    } else {
        pid->deriv = deriv_raw;
    }

    /* =================================================================
     * 5. Output = Kp·e + Ki·∫e + Kd·Δe
     * ================================================================= */
    output_raw = pid->kp * pid->error
               + pid->ki * pid->integral
               + pid->kd * pid->deriv;

    /* ---- Output clamping ---- */
    if (pid->output_limit > 0.0f) {
        if (output_raw >  pid->output_limit)
            output_raw =  pid->output_limit;
        if (output_raw < -pid->output_limit)
            output_raw = -pid->output_limit;
    }

    pid->output = output_raw;
    return output_raw;
}
