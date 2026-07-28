/**********************************************************************************************************************
 * \file control_steer.h
 * \brief Steering angle position PID — 380 gear-motor + absolute encoder.
 *
 * The steering actuator is a DC gear-motor:  PWM duty controls motor SPEED,
 * the gearbox + absolute encoder provide angle feedback.  The PID closes the
 * position loop:  angle error → motor speed command (signed duty).
 *
 * PID output is a SIGNED duty value in [-output_limit, +output_limit].
 * The hardware zero-offset (5000) is added by motor_output() internally —
 * do NOT add duty_center here.
 *
 * Control formula:
 *   e      = target - measured   [deg]
 *   u      = Kp·e + Ki·∫e + Kd·Δe   [ticks]  (speed command)
 *
 * Dependencies:  control_pid.h
 *
 * \copyright BSD 3-Clause
 *********************************************************************************************************************/

#ifndef CONTROL_STEER_H_
#define CONTROL_STEER_H_

#include <stdint.h>
#include <stdbool.h>
#include "control_pid.h"

#ifdef __cplusplus
extern "C" {
#endif

/* =========================================================================
 * 1. Configuration
 * ========================================================================= */

typedef struct {
    float   kp, ki, kd;            /* PID gains   [ticks/deg, ticks/deg/s, ...] */
    float   output_limit;          /* Output clamp          [ticks]              */
    float   integrator_limit;      /* Integral clamp        [ticks]              */
    float   deadzone_deg;          /* Error dead-zone       [deg]                */
    float   max_angle_deg;         /* Mechanical limit      [deg]                */
} steer_config_t;

/* =========================================================================
 * 2. Device Handle
 * ========================================================================= */

typedef struct {
    PID_t           pid;            /* Position PID                             */
    steer_config_t  config;         /* Configuration                            */

    float           target_deg;     /* Target angle           [deg]             */
    float           feedback_deg;   /* Measured angle         [deg]             */
    float           output;         /* Last signed duty output [ticks]          */
} steer_controller_t;

/* =========================================================================
 * 3. API
 * ========================================================================= */

bool steer_controller_init(steer_controller_t* ctrl,
                           const steer_config_t* config);

/**
 * @brief  Set target steering angle.
 * @param  target_deg  Desired angle [deg]: 0=forward, (-)=left, (+)=right.
 *                     Clamped to ±max_angle_deg internally.
 */
void steer_set_target(steer_controller_t* ctrl, float target_deg);

/**
 * @brief  Run one control iteration (position PID).
 *
 * The output is a signed motor speed command [ticks]:
 *   +out → motor turns right → angle increases
 *   -out → motor turns left  → angle decreases
 *    0   → motor stops
 *
 * Pass directly to motor_set_all().  The hardware offset (5000) is added
 * by motor_output() — do NOT add it here.
 *
 * @param  measured_deg  Current measured angle [deg]
 * @return Signed PWM duty [ticks], clamped to ±output_limit
 */
float steer_update(steer_controller_t* ctrl, float measured_deg);

/** Reset PID state. */
void steer_reset(steer_controller_t* ctrl);

/** Get last output [ticks] (signed). */
float steer_get_output(const steer_controller_t* ctrl);

#ifdef __cplusplus
}
#endif

#endif /* CONTROL_STEER_H_ */
