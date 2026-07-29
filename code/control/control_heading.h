/**********************************************************************************************************************
 * \file control_heading.h
 * \brief Heading (yaw) angle controller for Ackermann-steering vehicles.
 *
 * Controls the vehicle's heading angle ψ by converting heading error into
 * a yaw-rate command ω_cmd, which the existing ackermann_inverse() then
 * converts into a steering angle.
 *
 * =========================================================================
 * THEORY: Steering Angle vs Heading Angle
 * =========================================================================
 *
 *   dψ/dt = (v / L) · tan(δ)
 *
 *   ψ  = heading angle (yaw)    [rad]
 *   δ  = steer angle             [rad]
 *   v  = forward speed           [m/s]
 *   L  = wheelbase               [m]
 *
 * The steer angle δ controls the RATE OF CHANGE of ψ, NOT ψ directly.
 * This is a first-order non-holonomic constraint: you cannot instantly
 * change heading — you must drive forward (or backward) to turn.
 *
 * Control chain:
 *   ψ_error  ─→ [Heading PID] ─→ ω_cmd  ─→ [ackermann_inverse()] ─→ δ
 *
 *   Where ackermann_inverse computes:  δ = atan(L · ω / v)
 *
 * =========================================================================
 * TWO OPERATING MODES
 * =========================================================================
 *
 * 1. HEADING_MODE_ANGLE — lock to a specific heading
 *    e.g. "face north (ψ = 0°)"
 *    Uses a PID controller on heading error.
 *
 * 2. HEADING_MODE_RATE — direct yaw-rate command (pass-through)
 *    e.g. remote control joystick → ω_cmd
 *    The controller acts as a rate limiter + soft clamp.
 *
 * =========================================================================
 * HEADING ERROR WRAPPING
 * =========================================================================
 *
 * Heading error must always be wrapped to [-π, +π] before entering the PID.
 * Without wrapping, a 359° → 1° transition would produce a 358° error
 * instead of the correct 2° error.
 *
 * =========================================================================
 * LOW-SPEED / STATIONARY BEHAVIOUR
 * =========================================================================
 *
 * When v ≈ 0, the kinematic equation dψ/dt = (v/L)·tan(δ) produces zero
 * yaw rate regardless of steer angle.  The controller handles this by:
 *   - Freezing the integrator when |v| < v_min
 *   - Optionally allowing a "stationary steer" command for alignment
 *
 * Dependencies:  control_pid.h
 *
 * \copyright BSD 3-Clause
 *********************************************************************************************************************/

#ifndef CONTROL_HEADING_H_
#define CONTROL_HEADING_H_

#include <stdint.h>
#include <stdbool.h>
#include "control_pid.h"

#ifdef __cplusplus
extern "C" {
#endif

/* =========================================================================
 * 1. Operating Mode
 * ========================================================================= */

typedef enum {
    HEADING_MODE_ANGLE  = 0,    /* Lock to a specific heading ψ_target     */
    HEADING_MODE_RATE   = 1,    /* Direct yaw-rate pass-through ω_target    */
} heading_mode_t;

/* =========================================================================
 * 2. Configuration
 * ========================================================================= */

typedef struct {
    /* ---- PID gains (heading error [rad] → yaw rate [rad/s]) ---- */
    float   kp;                     /* Proportional [1/s]  (rad/s per rad error) */
    float   ki;                     /* Integral     [1/s²]                        */
    float   kd;                     /* Derivative   [s]     (predictive damping)  */

    /* ---- Limits ---- */
    float   max_omega;              /* Max yaw-rate output      [rad/s]           */
    float   integrator_limit;       /* Integral windup clamp    [rad/s]           */
    float   max_heading_error;      /* Saturate heading error   [rad]             */

    /* ---- Low-speed handling ---- */
    float   v_min;                  /* Below this speed, freeze integrator  [m/s] */
    float   stationary_omega;       /* Max ω when stationary (open-loop) [rad/s]  */

} heading_config_t;

/* =========================================================================
 * 3. Device Handle
 * ========================================================================= */

typedef struct {
    PID_t               pid;                /* Heading → ω PID                   */
    heading_config_t    config;             /* Configuration                     */
    heading_mode_t      mode;               /* Current mode                      */

    float               heading_target;     /* Desired heading [rad] (ANGLE mode)*/
    float               omega_target;       /* Desired yaw rate [rad/s] (RATE)   */

    float               heading_current;    /* Latest measured heading [rad]      */
    float               speed_current;      /* Latest measured speed [m/s]        */

    float               omega_cmd;          /* Output: desired yaw rate [rad/s]   */

} heading_controller_t;

/* =========================================================================
 * 4. API
 * ========================================================================= */

/**
 * @brief  Initialise the heading controller.
 * @param  ctrl    Device handle (caller-allocated)
 * @param  config  Configuration (NULL = defaults)
 * @return true on success
 */
bool heading_controller_init(heading_controller_t* ctrl,
                             const heading_config_t* config);

/**
 * @brief  Set the operating mode.
 *
 * ANGLE mode:  controller locks to heading_target via PID.
 * RATE mode:   controller passes through omega_target (rate-limited).
 */
void heading_set_mode(heading_controller_t* ctrl, heading_mode_t mode);

/**
 * @brief  Set the target heading angle [rad] (ANGLE mode).
 *         Automatically wraps to [-π, +π].
 */
void heading_set_target(heading_controller_t* ctrl, float heading_rad);

/**
 * @brief  Set the target yaw rate [rad/s] (RATE mode).
 *         Clamped to ±max_omega.
 */
void heading_set_rate(heading_controller_t* ctrl, float omega_rads);

/**
 * @brief  Run one control iteration.
 *
 * Feeds the latest heading + speed measurement and computes ω_cmd.
 * Call at 50-200 Hz (typical: 100 Hz).
 *
 * @param  heading_rad   Current measured heading (from EKF / IMU) [rad]
 * @param  speed_ms      Current forward speed [m/s]
 * @param  dt            Time since last call [s]
 * @return Desired yaw rate ω_cmd [rad/s], clamped to ±max_omega
 */
float heading_update(heading_controller_t* ctrl,
                     float heading_rad, float speed_ms, float dt);

/**
 * @brief  Get the last computed yaw-rate command.
 */
float heading_get_omega(const heading_controller_t* ctrl);

/**
 * @brief  Get current heading error [rad] (wrapped to ±π).
 */
float heading_get_error(const heading_controller_t* ctrl);

/**
 * @brief  Reset PID integrator and derivative state.
 *         Call on mode switch, estop, or after large external disturbances.
 */
void heading_reset(heading_controller_t* ctrl);

/**
 * @brief  Configure PID gains at runtime (e.g. gain scheduling by speed).
 */
void heading_set_gains(heading_controller_t* ctrl, float kp, float ki, float kd);

#ifdef __cplusplus
}
#endif

#endif /* CONTROL_HEADING_H_ */
