/**********************************************************************************************************************
 * \file control_motor.h
 * \brief Triple DC motor PWM driver (zf_driver PWM + GPIO, AURIX TC26x).
 *
 * All three channels are identical DC motors controlled by PWM:
 *   - CH_LEFT:   Left  rear drive motor
 *   - CH_RIGHT:  Right rear drive motor
 *   - CH_SERVO:  Steering motor (380 motor + gearbox + absolute encoder)
 *
 * They share the same PWM frequency, the same zero-offset (5000 = stop),
 * and the same duty range [-5000, +5000].  Only pin assignments differ.
 *
 * Features:
 *   - Configurable output clamping per channel
 *   - Optional sliding-window or low-pass filter per channel
 *   - Signed duty API: 0=stop, ±5000=full speed
 *   - Normalised API:   [-1.0, +1.0] → signed duty mapping
 *
 * Dependencies:
 *   - zf_driver_pwm.h    (pwm_init, pwm_set_duty)
 *   - zf_driver_gpio.h   (gpio_init, gpio_high, gpio_low)
 *   - control_kconfig.h  (MOTOR_DRV_*, STEER_DRV_*)
 *
 * Hardware connection (AURIX TC26x, ATOM PWM):
 *   MOTOR_DRV_L_PH  -> ATOM3_CH3  (P00_12)   Left  drive motor
 *   MOTOR_DRV_L_EN  -> GPIO       (P00_8)    Left  drive enable
 *   MOTOR_DRV_R_PH  -> ATOM0_CH6  (P02_6)    Right drive motor
 *   MOTOR_DRV_R_EN  -> GPIO       (P02_7)    Right drive enable
 *   STEER_DRV_PH    -> ATOM2_CH3  (P15_0)    Steering motor
 *   STEER_DRV_EN    -> GPIO       (P15_1)    Steering enable
 *
 * \copyright BSD 3-Clause
 *********************************************************************************************************************/

#ifndef CONTROL_MOTOR_H_
#define CONTROL_MOTOR_H_

#include <stdint.h>
#include <stdbool.h>
#include "control_kconfig.h"

#ifdef __cplusplus
extern "C" {
#endif

/* =========================================================================
 * 1. Motor Channel Selection
 * ========================================================================= */

typedef enum {
    MOTOR_CH_LEFT   = 0,       /* Left  rear drive motor          */
    MOTOR_CH_RIGHT  = 1,       /* Right rear drive motor          */
    MOTOR_CH_SERVO  = 2,       /* Steering motor (380 + gearbox)  */
    MOTOR_CH_MAX    = 3,
} motor_channel_t;

/* =========================================================================
 * 2. Filter Configuration Enums
 * ========================================================================= */

/** @brief Filter type applied to PWM duty output */
typedef enum {
    MOTOR_FILTER_NONE       = 0,    /* Pass-through, no filtering       */
    MOTOR_FILTER_SLIDING    = 1,    /* Sliding-window moving average    */
    MOTOR_FILTER_LOWPASS    = 2,    /* First-order IIR low-pass         */
} motor_filter_type_t;

/* =========================================================================
 * 3. Configuration Structure (per-channel filter settings)
 * ========================================================================= */

typedef struct {
    motor_filter_type_t filter_type;       /* Filter mode                        */
    uint8_t             filter_window;     /* Window size (sliding)              */
    float               filter_alpha;      /* Smoothing factor (low-pass, 0~1)   */
} motor_filter_config_t;

typedef struct {
    uint32_t              pwm_freq_hz;     /* PWM frequency [Hz] (default 20000) */
    int32_t               duty_zero;       /* PWM duty at neutral  [ticks]       */
    int32_t               duty_max;        /* Max duty (clamp)     [ticks]       */

    /* Per-channel filter configuration */
    motor_filter_config_t filter[MOTOR_CH_MAX];
} motor_config_t;

/* =========================================================================
 * 4. PWM Output Data Structure
 * ========================================================================= */

typedef struct {
    int32_t duty[MOTOR_CH_MAX];   /* Raw duty-cycle target [ticks] (signed) */
} motor_pwm_t;

/* =========================================================================
 * 5. Device Handle
 * ========================================================================= */

typedef struct {
    motor_config_t    config;               /* Current configuration               */

    /* ---- Filter state (static windowing / IIR memory) ---- */
    float             filter_buf[MOTOR_CH_MAX][8];  /* Sliding-window buffers      */
    uint8_t           filter_idx[MOTOR_CH_MAX];     /* Ring-buffer write index     */
    float             filter_last[MOTOR_CH_MAX];    /* Previous output (low-pass)  */

    /* ---- Current output state ---- */
    motor_pwm_t       output;               /* Last written PWM duty values        */
} motor_t;

/* =========================================================================
 * 6. Duty Range Convention
 *
 * All duty values use a SIGNED convention in user-facing API:
 *
 *   duty =    0  →  motor stop      (hardware PWM = duty_zero = 5000)
 *   duty = +N   →  forward  at N/5000  (hardware PWM = 5000 + N)
 *   duty = -N   →  reverse  at N/5000  (hardware PWM = 5000 - N)
 *
 *   Valid range for ALL channels:   [-5000, +5000]  (MOTOR_DRV_OUTMAX)
 *
 * The hardware offset (duty_zero = 5000) is added internally in motor_output().
 * User code should NEVER add 5000 manually — always use the signed convention.
 * ========================================================================= */

/* =========================================================================
 * 7. API
 * ========================================================================= */

/**
 * @brief  Initialise motor PWM hardware and device handle.
 * @param  dev     Pointer to device handle (caller-allocated)
 * @param  config  Pointer to configuration (NULL = use defaults from kconfig)
 * @return true on success
 */
bool motor_init(motor_t* dev, const motor_config_t* config);

/**
 * @brief  Write PWM duty values to hardware (with optional filter + clamp).
 * @note   Call this at the control-loop rate (e.g. 1 kHz).
 *
 * Internally adds duty_zero offset:  hardware_PWM = signed_duty + duty_zero.
 */
void motor_output(motor_t* dev);

/**
 * @brief  Set raw duty target for a single channel (no HW write yet).
 *
 * @param  dev    Device handle
 * @param  ch     Channel selector
 * @param  duty   Signed duty-cycle value [ticks],  range [-5000, +5000].
 *                0 = stop.  Out-of-range values are auto-clamped.
 */
void motor_set_duty(motor_t* dev, motor_channel_t ch, int32_t duty);

/**
 * @brief  Set raw duty targets for all three channels at once.
 *
 * @param  dev     Device handle
 * @param  duty_l  Left  drive motor   signed duty [-5000, +5000]
 * @param  duty_r  Right drive motor   signed duty [-5000, +5000]
 * @param  duty_s  Steering motor      signed duty [-5000, +5000]
 *
 * Values are auto-clamped to ±duty_max before storage.
 */
void motor_set_all(motor_t* dev, int32_t duty_l, int32_t duty_r, int32_t duty_s);

/**
 * @brief  Convenience: set duty using normalised range [-1.0, +1.0].
 *
 * @param  dev     Device handle
 * @param  ch      Channel selector
 * @param  norm    Normalised duty:  -1.0 = full reverse,  0 = stop,  +1.0 = full forward.
 *                 Internally mapped:  norm * duty_max → signed duty.
 */
void motor_set_normalized(motor_t* dev, motor_channel_t ch, float norm);

/**
 * @brief  Convenience: set all channels using normalised range [-1.0, +1.0].
 */
void motor_set_all_normalized(motor_t* dev, float norm_l, float norm_r, float norm_s);

/**
 * @brief  Get the last written (post-filter, post-clamp) duty value.
 * @param  dev  Device handle
 * @param  ch   Channel selector
 * @return Last output duty [ticks] (signed convention, 0 = stop)
 *
 * To convert to hardware register value:  result + duty_zero.
 */
int32_t motor_get_output_duty(const motor_t* dev, motor_channel_t ch);

/**
 * @brief  Get the hardware PWM value that was last written to the timer register.
 * @return Hardware compare-register value (typically 0~10000, 5000=stop).
 */
int32_t motor_get_hw_duty(const motor_t* dev, motor_channel_t ch);

/**
 * @brief  Enable a motor channel (assert EN pin).
 */
void motor_enable(motor_t* dev, motor_channel_t ch);

/**
 * @brief  Disable a motor channel (de-assert EN pin, set duty to zero).
 */
void motor_disable(motor_t* dev, motor_channel_t ch);

#ifdef __cplusplus
}
#endif

#endif /* CONTROL_MOTOR_H_ */
