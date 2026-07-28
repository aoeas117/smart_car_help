/**********************************************************************************************************************
 * \file control_encoder.h
 * \brief Motor encoder driver — incremental (TIM quadrature) + absolute (SPI) (AURIX TC26x).
 *
 * Features:
 *   - Two incremental encoder channels (left / right wheel) via TIM encoder mode
 *   - One absolute encoder channel (steering angle) via SPI
 *   - Optional per-channel sliding-window or low-pass filtering
 *   - Raw counts → physical units conversion (speed [m/s], angle [deg])
 *   - Auto zero-offset calibration for absolute encoder
 *
 * Dependencies:
 *   - zf_driver_encoder.h             (encoder_dir_init, encoder_get_count, encoder_clear_count)
 *   - zf_device_absolute_encoder.h    (absolute_encoder_init, absolute_encoder_get_location)
 *   - zf_driver_timer.h              (system_getval_us — dt from system clock)
 *   - control_kconfig.h               (MOTOR_ENC_*, SERVO_ENC_*)
 *
 * Hardware connection:
 *   TIM4_ENCODER  CH1=P02_8  CH2=P00_9   Left  wheel incremental encoder
 *   TIM5_ENCODER  CH1=P10_3  CH2=P10_1   Right wheel incremental encoder
 *   SPI_0         SCK/MOSI/MISO/CS       Steering absolute encoder (14-bit)
 *
 * \copyright BSD 3-Clause
 *********************************************************************************************************************/

#ifndef CONTROL_ENCODER_H_
#define CONTROL_ENCODER_H_

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* =========================================================================
 * 1. Encoder Channel Selection
 * ========================================================================= */

typedef enum {
    ENC_CH_LEFT   = 0,        /* Left  wheel incremental encoder (TIM4)  */
    ENC_CH_RIGHT  = 1,        /* Right wheel incremental encoder (TIM5)  */
    ENC_CH_SERVO  = 2,        /* Steering absolute encoder    (SPI0)     */
    ENC_CH_MAX    = 3,
} encoder_channel_t;

/* =========================================================================
 * 2. Encoder Type
 * ========================================================================= */

typedef enum {
    ENC_TYPE_INCREMENTAL = 0,   /* TIM quadrature encoder (direction + count) */
    ENC_TYPE_ABSOLUTE    = 1,   /* SPI absolute encoder  (14-bit angle)      */
} encoder_type_t;

/* =========================================================================
 * 3. Filter Configuration Enums
 * ========================================================================= */

/** @brief Filter type applied to raw encoder readings */
typedef enum {
    ENC_FILTER_NONE     = 0,    /* Pass-through, no filtering         */
    ENC_FILTER_SLIDING  = 1,    /* Sliding-window moving average      */
    ENC_FILTER_LOWPASS  = 2,    /* First-order IIR low-pass           */
} encoder_filter_type_t;

/* =========================================================================
 * 4. Configuration Structure
 * ========================================================================= */

typedef struct {
    encoder_filter_type_t filter_type;       /* Filter mode                          */
    uint8_t               filter_window;     /* Window size (sliding, max 8)         */
    float                 filter_alpha;      /* Smoothing factor (low-pass, 0~1)     */
} encoder_filter_config_t;

typedef struct {
    /* ---- Conversion factors (raw counts → physical units) ---- */
    float   inc_speed_factor;      /* Incremental: counts→speed scale             */
    float   abs_deg_per_count;     /* Absolute: degrees per encoder count.
                                     *   +value: raw increase → positive angle (right)
                                     *   -value: flip steering L/R direction      */

    /* ---- Absolute encoder zero offset (set during calibration) ----
     * Calibrate with wheels pointing straight ahead.
     * angle = (raw - offset) * abs_deg_per_count
     *   0° = forward,  negative = left,  positive = right  */
    int16_t abs_zero_offset;

    /* ---- Per-channel filter configuration ---- */
    encoder_filter_config_t filter[ENC_CH_MAX];
} encoder_config_t;

/* =========================================================================
 * 5. Raw Data Structure (raw sensor readings)
 * ========================================================================= */

typedef struct {
    int16_t raw[ENC_CH_MAX];        /* Raw encoder counts (incremental: delta, absolute: position) */
} encoder_raw_data_t;

/* =========================================================================
 * 6. Physical Data Structure (converted to SI / engineering units)
 * ========================================================================= */

typedef struct {
    float speed_left;               /* Left  wheel speed    [m/s]           */
    float speed_right;              /* Right wheel speed    [m/s]           */
    float angle_deg;                /* Steering angle [deg], 0=forward,
                                       negative=left, positive=right       */
    float dt_s;                     /* Actual dt since last read [s]        */
    uint32_t timestamp_us;          /* Sample timestamp     [us]            */
} encoder_phy_data_t;

/* =========================================================================
 * 7. Device Handle
 * ========================================================================= */

typedef struct {
    encoder_config_t    config;                       /* Current configuration               */

    /* ---- Filter state (per-channel) ---- */
    float               filter_buf[ENC_CH_MAX][8];    /* Sliding-window ring buffers        */
    uint8_t             filter_idx[ENC_CH_MAX];       /* Ring-buffer write index            */
    float               filter_last[ENC_CH_MAX];      /* Previous output (low-pass memory)  */

    /* ---- Latest readings ---- */
    encoder_raw_data_t  raw;                          /* Most recent raw readings           */
    encoder_phy_data_t  phy;                          /* Most recent physical values        */

    /* ---- Timing (dt from system clock, like icm42688) ---- */
    uint32_t            last_read_us;                 /* Timestamp of previous read [us]    */

    /* ---- Wrap-around tracking (encoder range 0-4095) ---- */
    float               prev_raw_s;                   /* Previous raw steering value         */
    float               turn_accum;                   /* Accumulated full turns [raw units] */
    bool                wrap_ready;                   /* prev_raw_s has been initialised    */

    /* ---- Absolute encoder state ---- */
    bool                abs_initialised;              /* SPI + device init done flag        */
} encoder_t;

/* =========================================================================
 * 8. API
 * ========================================================================= */

/**
 * @brief  Initialise encoder hardware and device handle.
 * @param  dev     Pointer to device handle (caller-allocated)
 * @param  config  Pointer to configuration (NULL = use defaults from kconfig)
 * @return true on success
 *
 * Initialises both incremental (TIM quadrature) and absolute (SPI) encoders.
 * The absolute encoder is self-checked via its internal register read.
 */
bool encoder_init(encoder_t* dev, const encoder_config_t* config);

/**
 * @brief  Read all encoder channels and update raw + physical data in the handle.
 * @param  dev  Device handle
 *
 * DT is automatically computed from system clock (like icm42688).
 * Incremental counters are cleared after each read — raw values are deltas.
 * Call at a fixed rate (e.g. 1 kHz).
 */
void encoder_read(encoder_t* dev);

/**
 * @brief  Get the latest raw readings.
 * @param  dev  Device handle
 * @param  raw  Output pointer (caller-allocated), deep-copied
 * @return true on success
 */
bool encoder_get_raw(const encoder_t* dev, encoder_raw_data_t* raw);

/**
 * @brief  Get the latest physical (converted) readings.
 *
 * The phy struct includes dt_s and timestamp_us — use these if you need
 * to know the actual sample interval or time of acquisition.
 *
 * @param  dev  Device handle
 * @param  phy  Output pointer (caller-allocated), deep-copied
 * @return true on success
 */
bool encoder_get_phy(const encoder_t* dev, encoder_phy_data_t* phy);

/**
 * @brief  Convenience: read → get physical in one call.
 * @param  dev   Device handle
 * @param  phy   Output pointer for physical data (includes dt_s + timestamp)
 * @return true on success
 */
bool encoder_read_phy(encoder_t* dev, encoder_phy_data_t* phy);

/**
 * @brief  Set the absolute encoder zero-offset (in raw counts).
 * @param  dev     Device handle
 * @param  offset  New zero-offset value [counts]
 *
 * The physical angle is computed as: angle = (raw - offset) * deg_per_count.
 * Use this to align the steering centre after mechanical assembly.
 */
void encoder_set_zero_offset(encoder_t* dev, int16_t offset);

/**
 * @brief  Calibrate zero offset: snap current absolute position as zero.
 * @param  dev  Device handle
 *
 * Reads the current absolute encoder position and stores it as the new
 * zero offset so that the steering angle reads 0° at the current position.
 */
void encoder_calibrate_zero(encoder_t* dev);

#ifdef __cplusplus
}
#endif

#endif /* CONTROL_ENCODER_H_ */
