/**********************************************************************************************************************
 * \file control_steer.c
 * \brief Steering angle position PID — 380 gear-motor + absolute encoder.
 *
 * PID output = signed motor speed command [ticks].
 * +out → motor turns right, -out → motor turns left, 0 → stop.
 *
 * The hardware zero-offset (5000) is handled by motor_output() internally.
 *
 * \copyright BSD 3-Clause
 *********************************************************************************************************************/

#include "control_steer.h"
#include <math.h>
#include <string.h>

/* =========================================================================
 * 1. Default Configuration
 * ========================================================================= */

static const steer_config_t kDefaultConfig = {
    .kp               = 0.0f,
    .ki               = 0.0f,
    .kd               = 0.0f,
    .output_limit     = 4000.0f,
    .integrator_limit = 1000.0f,
    .deadzone_deg     = 0.1f,
    .max_angle_deg    = 75.0f,
};

/* =========================================================================
 * 2. API
 * ========================================================================= */

bool steer_controller_init(steer_controller_t* ctrl,
                           const steer_config_t* config)
{
    if (!ctrl) return false;

    ctrl->config = (config != NULL) ? *config : kDefaultConfig;

    PID_Init(&ctrl->pid,
             ctrl->config.kp,
             ctrl->config.ki,
             ctrl->config.kd,
             ctrl->config.output_limit,
             ctrl->config.integrator_limit);

    ctrl->target_deg   = 0.0f;
    ctrl->feedback_deg = 0.0f;
    ctrl->output       = 0.0f;

    return true;
}

void steer_set_target(steer_controller_t* ctrl, float target_deg)
{
    if (!ctrl) return;

    if (target_deg >  ctrl->config.max_angle_deg)
        target_deg =  ctrl->config.max_angle_deg;
    if (target_deg < -ctrl->config.max_angle_deg)
        target_deg = -ctrl->config.max_angle_deg;

    ctrl->target_deg = target_deg;
}

float steer_update(steer_controller_t* ctrl, float measured_deg)
{
    float error;

    if (!ctrl) return 0.0f;

    ctrl->feedback_deg = measured_deg;

    /* ---- Dead-zone ---- */
    error = ctrl->target_deg - measured_deg;
    if (fabsf(error) < ctrl->config.deadzone_deg) {
        error = 0.0f;
    }

    /* ---- Position PID: angle error → motor speed command [ticks] ---- */
    ctrl->output = PID_Update(&ctrl->pid, ctrl->target_deg, measured_deg);

    return ctrl->output;
}

void steer_reset(steer_controller_t* ctrl)
{
    if (!ctrl) return;
    PID_Reset(&ctrl->pid);
    ctrl->target_deg   = 0.0f;
    ctrl->feedback_deg = 0.0f;
    ctrl->output       = 0.0f;
}

float steer_get_output(const steer_controller_t* ctrl)
{
    if (!ctrl) return 0.0f;
    return ctrl->output;
}
