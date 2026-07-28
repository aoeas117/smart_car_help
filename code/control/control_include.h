/**********************************************************************************************************************
 * \file control_include.h
 * \brief Central include header for the vehicle control subsystem.
 *
 * Include this single header to pull in all control modules:
 *
 *   Hardware Abstraction:
 *     control_motor.h      — Motor PWM driver
 *     control_encoder.h    — Encoder driver (incremental + absolute)
 *
 *   Motion Control:
 *     control_speed.h      — Per-wheel speed PID controller
 *     control_ackermann.h  — Ackermann kinematics + odometry
 *     control_path.h       — Path planner (Pure Pursuit)
 *     control_chassis.h    — Chassis orchestrator (unified motion API)
 *
 *   Navigation:
 *     control_attitude.h   — EKF navigation wrapper (IMU+GPS+wheel odom)
 *
 *   Utilities:
 *     control_pid.h        — Generic PID controller
 *     control_fuzzy.h      — Fuzzy PID auto-tuner
 *     control_filiter.h    — Filter library (sliding, kalman)
 *
 *   I/O:
 *     control_remote.h     — RC receiver (ANO protocol, ano_base library)
 *
 *   Application:
 *     control_user.h       — Top-level mode dispatch + scheduling
 *
 * \copyright BSD 3-Clause
 *********************************************************************************************************************/

#ifndef CONTROL_INCLUDE_H_
#define CONTROL_INCLUDE_H_

/* ---- Hardware drivers ---- */
#include "control_motor.h"
#include "control_encoder.h"

/* ---- Motion control ---- */
#include "control_speed.h"
#include "control_steer.h"
#include "control_bicycle.h"
#include "control_path.h"
#include "control_chassis.h"

/* ---- Navigation ---- */
#include "control_attitude.h"

/* ---- Algorithm library ---- */
#include "control_pid.h"
#include "control_fuzzy.h"
#include "control_filiter.h"

/* ---- I/O ---- */
#include "control_remote.h"

/* ---- Application ---- */
#include "control_user.h"

#endif /* CONTROL_INCLUDE_H_ */
