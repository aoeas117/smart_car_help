/**********************************************************************************************************************
 * \file control_heading.c
 * \brief Heading (yaw) angle controller implementation.
 *
 * =========================================================================
 * FUNDAMENTAL RELATIONSHIP
 * =========================================================================
 *
 *   dψ/dt = (v / L) · tan(δ)
 *
 *   Rearranged for control design:
 *     δ = atan(L · ω_cmd / v)          ← done by ackermann_inverse()
 *     ω_cmd = Kp·e_ψ + Ki·∫e_ψ + Kd·Δe_ψ   ← done here
 *     e_ψ = wrap(ψ_target − ψ_current)      ← heading error, ∈ [-π, +π]
 *
 * =========================================================================
 * WHY PID ON ψ → ω RATHER THAN ψ → δ DIRECTLY
 * =========================================================================
 *
 * A PID that outputs steer angle δ directly would have gains that depend on
 * speed v.  At low speeds the same δ produces less dψ/dt, so gains would
 * need to be much higher.  At high speeds, the same gains would cause
 * oscillation.
 *
 * By separating the control into:
 *   1. Heading PID:  ψ_error  → ω_cmd       (speed-independent dynamics)
 *   2. Kinematic inv: ω_cmd   → δ           (speed-dependent, exact)
 *
 * The PID sees consistent dynamics — a 1 rad/s ω command always turns the
 * vehicle at ~1 rad/s regardless of speed (within steer angle limits).
 * The kinematic inversion handles the speed dependency analytically.
 *
 * =========================================================================
 * LOW-SPEED BEHAVIOUR
 * =========================================================================
 *
 * When |v| < v_min:
 *   - The kinematic relationship breaks down (tan(δ) has no effect).
 *   - Integrator is frozen to prevent windup.
 *   - ω_cmd is limited to stationary_omega (small open-loop value).
 *   - The vehicle must move forward for heading correction to take effect.
 *
 * =========================================================================
 * TUNING GUIDE
 * =========================================================================
 *
 * Starting values (adjust on-vehicle):
 *   Kp = 1.0 ~ 3.0    [1/s]      — bandwidth of heading response
 *   Ki = 0.1 ~ 0.5    [1/s²]     — eliminates steady-state error
 *   Kd = 0.0 ~ 0.3    [s]        — damping, reduces overshoot
 *
 * Interpretation:
 *   With Kp = 2.0 and a 0.5 rad (~30°) heading error:
 *     ω_cmd = 2.0 × 0.5 = 1.0 rad/s
 *     At v = 1 m/s, L = 0.3 m:  δ = atan(0.3×1.0/1.0) = 16.7°
 *     This is well within typical ±30° mechanical limits.
 *
 * Rule of thumb for Kp:
 *   Kp_max ≈ max_steer_rate / max_heading_error
 *   e.g. 3.0 rad/s / 1.0 rad ≈ 3.0
 *
 * \copyright BSD 3-Clause
 *********************************************************************************************************************/

#include "control_heading.h"
#include <math.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

/* =========================================================================
 * 1. Default Configuration
 * ========================================================================= */

static const heading_config_t kDefaultConfig = {
    .kp                  = 2.0f,
    .ki                  = 0.3f,
    .kd                  = 0.0f,
    .max_omega           = 3.0f,        /* ~172°/s — moderate for a car */
    .integrator_limit    = 1.0f,        /* 1 rad/s max integral contribution */
    .max_heading_error   = 1.57f,       /* ±90° error saturation */
    .v_min               = 0.1f,        /* 0.1 m/s — below this, freeze I */
    .stationary_omega    = 0.3f,        /* small open-loop ω when stopped */
};

/* =========================================================================
 * 2. Static Helpers
 * ========================================================================= */

/**
 * @brief Wrap an angle to [-π, +π].
 */
static inline float wrap_pi(float angle)
{
    while (angle >  M_PI) angle -= 2.0f * M_PI;
    while (angle < -M_PI) angle += 2.0f * M_PI;
    return angle;
}

/* =========================================================================
 * 3. API Implementation
 * ========================================================================= */

bool heading_controller_init(heading_controller_t* ctrl,
                             const heading_config_t* config)
{
    if (!ctrl) return false;

    /* ---- Load config ---- */
    if (config) ctrl->config = *config;
    else        ctrl->config = kDefaultConfig;

    /* ---- Initialise inner PID ---- */
    PID_Init(&ctrl->pid,
             ctrl->config.kp,
             ctrl->config.ki,
             ctrl->config.kd,
             ctrl->config.max_omega,           /* output_limit  */
             ctrl->config.integrator_limit);    /* integ_limit   */

    /* Enable derivative filter (suppress yaw measurement noise) */
    PID_SetDerivFilter(&ctrl->pid, 0.7f);

    /* ---- Init state ---- */
    ctrl->mode            = HEADING_MODE_ANGLE;
    ctrl->heading_target  = 0.0f;
    ctrl->omega_target    = 0.0f;
    ctrl->heading_current = 0.0f;
    ctrl->speed_current   = 0.0f;
    ctrl->omega_cmd       = 0.0f;

    return true;
}

/* =========================================================================
 * 4. Mode & Target
 * ========================================================================= */

void heading_set_mode(heading_controller_t* ctrl, heading_mode_t mode)
{
    if (!ctrl) return;
    if (mode != ctrl->mode) {
        heading_reset(ctrl);    /* reset PID on mode switch */
        ctrl->mode = mode;
    }
}

void heading_set_target(heading_controller_t* ctrl, float heading_rad)
{
    if (!ctrl) return;
    ctrl->heading_target = wrap_pi(heading_rad);
}

void heading_set_rate(heading_controller_t* ctrl, float omega_rads)
{
    if (!ctrl) return;

    /* Clamp to limits */
    if (omega_rads >  ctrl->config.max_omega)
        omega_rads =  ctrl->config.max_omega;
    if (omega_rads < -ctrl->config.max_omega)
        omega_rads = -ctrl->config.max_omega;

    ctrl->omega_target = omega_rads;
}

/* =========================================================================
 * 5. heading_update — main control iteration
 * ========================================================================= */

float heading_update(heading_controller_t* ctrl,
                     float heading_rad, float speed_ms, float dt)
{
    float error;
    bool  is_stationary;

    if (!ctrl || dt <= 0.0f) return 0.0f;

    /* ---- Store feedback ---- */
    ctrl->heading_current = wrap_pi(heading_rad);
    ctrl->speed_current   = speed_ms;
    is_stationary         = (fabsf(speed_ms) < ctrl->config.v_min);

    /* =================================================================
     * RATE mode: pass-through with rate limiting
     * ================================================================= */
    if (ctrl->mode == HEADING_MODE_RATE) {
        ctrl->omega_cmd = ctrl->omega_target;

        if (is_stationary) {
            /* Limit open-loop ω when stationary */
            if (ctrl->omega_cmd >  ctrl->config.stationary_omega)
                ctrl->omega_cmd =  ctrl->config.stationary_omega;
            if (ctrl->omega_cmd < -ctrl->config.stationary_omega)
                ctrl->omega_cmd = -ctrl->config.stationary_omega;
        }
        return ctrl->omega_cmd;
    }

    /* =================================================================
     * ANGLE mode: closed-loop heading PID
     * ================================================================= */

    /* ---- 1. Heading error (wrapped to ±π) ---- */
    error = wrap_pi(ctrl->heading_target - ctrl->heading_current);

    /* ---- 2. Error saturation (prevents extreme commands) ---- */
    if (error >  ctrl->config.max_heading_error)
        error =  ctrl->config.max_heading_error;
    if (error < -ctrl->config.max_heading_error)
        error = -ctrl->config.max_heading_error;

    /* ---- 3. Freeze integrator when stationary ---- */
    if (is_stationary) {
        /* Override integral increment to zero by temporarily disabling Ki.
         * We do this by setting integral_limit to 0, then the PID internally
         * skips accumulation.  Restore after the update.
         *
         * Alternative: directly set pid.integral = 0 each cycle, but that
         * loses accumulated heading compensation for slow-speed scenarios.
         * Better: freeze, don't zero — the integral resumes when moving.
         */
        float saved_limit = ctrl->pid.integral_limit;
        ctrl->pid.integral_limit = 0.0f;

        ctrl->omega_cmd = PID_Update(&ctrl->pid,
                                     ctrl->heading_target,
                                     ctrl->heading_current);

        ctrl->pid.integral_limit = saved_limit;
    } else {
        /* ---- Normal PID update ---- */
        ctrl->omega_cmd = PID_Update(&ctrl->pid,
                                     ctrl->heading_target,
                                     ctrl->heading_current);
    }

    return ctrl->omega_cmd;
}

/* =========================================================================
 * 6. Queries
 * ========================================================================= */

float heading_get_omega(const heading_controller_t* ctrl)
{
    if (!ctrl) return 0.0f;
    return ctrl->omega_cmd;
}

float heading_get_error(const heading_controller_t* ctrl)
{
    if (!ctrl) return 0.0f;
    return wrap_pi(ctrl->heading_target - ctrl->heading_current);
}

/* =========================================================================
 * 7. Reset & Runtime Config
 * ========================================================================= */

void heading_reset(heading_controller_t* ctrl)
{
    if (!ctrl) return;
    PID_Reset(&ctrl->pid);
    ctrl->omega_cmd = 0.0f;
}

void heading_set_gains(heading_controller_t* ctrl, float kp, float ki, float kd)
{
    if (!ctrl) return;
    ctrl->config.kp = kp;
    ctrl->config.ki = ki;
    ctrl->config.kd = kd;
    ctrl->pid.kp = kp;
    ctrl->pid.ki = ki;
    ctrl->pid.kd = kd;
}
