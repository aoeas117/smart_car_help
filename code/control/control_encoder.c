/**********************************************************************************************************************
 * \file control_encoder.c
 * \brief Motor encoder driver implementation — incremental (TIM) + absolute (SPI).
 *
 * Reads two incremental encoders (TIM4/TIM5 quadrature) for wheel speed and
 * one absolute encoder (SPI, 14-bit) for steering angle.  Raw counts are
 * filtered, converted to physical units, and stored in the device handle.
 *
 * Incremental counters are cleared after each read so raw values are deltas.
 *
 * \copyright BSD 3-Clause
 *********************************************************************************************************************/

#include "control_encoder.h"
#include "zf_driver_encoder.h"

/* 绝对编码器 CS 引脚 — 必须在 include 库头文件之前定义以覆盖默认值.
 * P20_13 已被 ICM42688 CS 占用, 此处需使用独立引脚 (按实际硬件接线修改) */
#define ABSOLUTE_ENCODER_CS_PIN  (P20_9)

#include "zf_device_absolute_encoder.h"
#include "zf_driver_timer.h"      /* system_getval_us */
#include <string.h>

/* =========================================================================
 * 1. Hardware Pin Mapping (from control_kconfig.h)
 * ========================================================================= */

/* ---- Left wheel incremental encoder (TIM4) ---- */
#ifndef MOTOR_ENC_L_TIMER
#define MOTOR_ENC_L_TIMER       (TIM4_ENCODER)
#endif
#ifndef MOTOR_ENC_L_CH1
#define MOTOR_ENC_L_CH1         (TIM4_ENCODER_CH1_P02_8)
#endif
#ifndef MOTOR_ENC_L_CH2
#define MOTOR_ENC_L_CH2         (TIM4_ENCODER_CH2_P00_9)
#endif

/* ---- Right wheel incremental encoder (TIM5) ---- */
#ifndef MOTOR_ENC_R_TIMER
#define MOTOR_ENC_R_TIMER       (TIM5_ENCODER)
#endif
#ifndef MOTOR_ENC_R_CH1
#define MOTOR_ENC_R_CH1         (TIM5_ENCODER_CH1_P10_3)
#endif
#ifndef MOTOR_ENC_R_CH2
#define MOTOR_ENC_R_CH2         (TIM5_ENCODER_CH2_P10_1)
#endif

/* =========================================================================
 * 2. Static Helper — Per-Channel Filtering
 * ========================================================================= */

/**
 * @brief Apply configured filter to a raw encoder value for one channel.
 * @returns Filtered value as float.
 */
static float apply_filter(encoder_t* dev, encoder_channel_t ch, float raw)
{
    const encoder_filter_config_t* fcfg = &dev->config.filter[ch];

    if (fcfg->filter_type == ENC_FILTER_NONE) {
        return raw;
    }

    float result = raw;

    if (fcfg->filter_type == ENC_FILTER_SLIDING) {
        /* ---- Sliding-window moving average ---- */
        uint8_t  win = fcfg->filter_window;
        float*   buf = dev->filter_buf[ch];
        uint8_t* idx = &dev->filter_idx[ch];

        if (win < 2) return raw;
        if (win > 8) win = 8;   /* buffer hard-cap */

        buf[*idx] = raw;
        *idx = (*idx + 1) % win;

        float sum = 0.0f;
        for (uint8_t i = 0; i < win; i++) sum += buf[i];
        result = sum / (float)win;
    }
    else if (fcfg->filter_type == ENC_FILTER_LOWPASS) {
        /* ---- First-order IIR: y[n] = α·y[n-1] + (1-α)·x[n] ---- */
        float alpha = fcfg->filter_alpha;
        float last  = dev->filter_last[ch];
        result = last * alpha + raw * (1.0f - alpha);
    }

    dev->filter_last[ch] = result;
    return result;
}

/* =========================================================================
 * 3. Static Helper — Incremental Encoder Read + Clear
 * ========================================================================= */

/**
 * @brief Read and clear one incremental encoder channel.
 * @param timer  TIM encoder index (TIM4_ENCODER / TIM5_ENCODER)
 * @return Raw delta count since last read [counts]
 */
static int16_t read_inc_encoder(encoder_index_enum timer)
{
    int16_t count = encoder_get_count(timer);
    encoder_clear_count(timer);
    return count;
}

/* =========================================================================
 * 4. Default Configuration
 * ========================================================================= */

static const encoder_config_t kDefaultConfig = {
    /* inc_speed_factor = 2πr / counts_per_rev  [m/count]
     *   = 2π × 0.1336 / 32768 ≈ 0.0000256 m/count
     * (原注释写的 "≈0.0000097638" 与实际取值不符, 是早期算错留下的;
     *  按实际值反推 counts_per_rev = 2π×0.1336/0.0000256366534 ≈ 32743。)
     *
     * 500Hz 下的速度量化 = factor / 0.002s = 0.0128 m/s, 够细, 不是瓶颈。
     * 注意 control_kconfig.h 的 ACK_ENC_COUNTS_PER_REV(1320) 是过时死值,
     * 与这里相差 25 倍, 没有任何代码引用它 —— 别拿它来算速度。 */
    .inc_speed_factor  = 0.0000256366534,
    .abs_deg_per_count =-0.0878906250f,      /* + → right turn = positive   */
    .abs_zero_offset   = 0,
    .filter = {
        [ENC_CH_LEFT]  = { .filter_type = ENC_FILTER_NONE, .filter_window = 4, .filter_alpha = 0.0f },
        [ENC_CH_RIGHT] = { .filter_type = ENC_FILTER_NONE, .filter_window = 4, .filter_alpha = 0.0f },
        [ENC_CH_SERVO] = { .filter_type = ENC_FILTER_NONE, .filter_window = 4, .filter_alpha = 0.0f },
    },
};

/* =========================================================================
 * 5. API Implementation
 * ========================================================================= */

bool encoder_init(encoder_t* dev, const encoder_config_t* config)
{
    if (!dev) return false;

    /* ---- Load configuration (NULL = use defaults) ---- */
    if (config) dev->config = *config;
    else        dev->config = kDefaultConfig;

    /* ---- Zero all runtime state ---- */
    memset(dev->filter_buf,  0, sizeof(dev->filter_buf));
    memset(dev->filter_idx,  0, sizeof(dev->filter_idx));
    memset(dev->filter_last, 0, sizeof(dev->filter_last));
    memset(&dev->raw,        0, sizeof(dev->raw));
    memset(&dev->phy,        0, sizeof(dev->phy));
    dev->last_read_us = 0;
    dev->prev_raw_s    = 0.0f;
    dev->turn_accum    = 0.0f;
    dev->wrap_ready    = false;

    /* ---- 1. Incremental encoders: direction-aware quadrature init ---- */
    encoder_dir_init(MOTOR_ENC_L_TIMER, MOTOR_ENC_L_CH1, MOTOR_ENC_L_CH2);
    encoder_dir_init(MOTOR_ENC_R_TIMER, MOTOR_ENC_R_CH1, MOTOR_ENC_R_CH2);

    /* Clear any stale counts from power-up */
    encoder_clear_count(MOTOR_ENC_L_TIMER);
    encoder_clear_count(MOTOR_ENC_R_TIMER);

    /* ---- 2. Absolute encoder: SPI device init ----
     * Library returns 0=success, 1=failure */
    dev->abs_initialised = (absolute_encoder_init() == 0);

    encoder_calibrate_zero(dev);
    return true;
}

void encoder_read(encoder_t* dev)
{
    uint32_t now_us;
    float    dt_s;
    int16_t  raw_l, raw_r, raw_s;
    float    fl, fr, fs;

    if (!dev) return;

    /* ---- Auto dt from system clock ----*/
    now_us = system_getval_us();
    if (dev->last_read_us == 0) {
        dt_s = 0.002f;                              /* first call: assume 500Hz */
    } else {
        dt_s = (float)(now_us - dev->last_read_us) * 1e-6f;
        if (dt_s <= 0.0f || dt_s > 0.2f) dt_s = 0.002f;  /* sanity clamp */
    }
    dev->last_read_us = now_us;

    /* ---- Incremental: read delta counts (auto-clear after read) ---- */
    raw_l =-read_inc_encoder(MOTOR_ENC_L_TIMER);
    raw_r = read_inc_encoder(MOTOR_ENC_R_TIMER);

    /* ---- Absolute: read current position ---- */
    raw_s = absolute_encoder_get_location();

    /* ---- Wrap-around detection on RAW value (BEFORE filtering!) ----
     * If raw jumps > half-range (2048), the encoder crossed the 0/4095
     * boundary.  Fix BEFORE filtering so the filter never sees the jump. */
    {
        float raw_f = (float)raw_s;
        if (dev->wrap_ready) {
            float delta = raw_f - dev->prev_raw_s;
            if (delta > 2048.0f) {
                dev->turn_accum -= 4096.0f;     /* crossed 4095→0 */
            } else if (delta < -2048.0f) {
                dev->turn_accum += 4096.0f;     /* crossed 0→4095 */
            }
        } else {
            dev->wrap_ready = true;             /* seed on first sample */
        }
        dev->prev_raw_s = raw_f;
    }

    /* ---- Filter raw values per channel ----
     * Steering uses continuous raw (with wrap compensation) so the
     * filter sees a smooth signal, not a 4095→0 jump. */
    fl = apply_filter(dev, ENC_CH_LEFT,  (float)raw_l);
    fr = apply_filter(dev, ENC_CH_RIGHT, (float)raw_r);
    fs = apply_filter(dev, ENC_CH_SERVO, (float)raw_s + dev->turn_accum);

    /* ---- Store filtered raw values ---- */
    dev->raw.raw[ENC_CH_LEFT]  = (int16_t)fl;
    dev->raw.raw[ENC_CH_RIGHT] = (int16_t)fr;
    dev->raw.raw[ENC_CH_SERVO] = (int16_t)fs;

    /* ---- Convert to physical units (speed = counts * factor / dt) ---- */
    dev->phy.speed_left   = fl * dev->config.inc_speed_factor / dt_s;
    dev->phy.speed_right  = fr * dev->config.inc_speed_factor / dt_s;

    /* Steering angle:  0=forward,  (-)=left,  (+)=right
     * fs already includes turn_accum, so just subtract zero_offset. */
    dev->phy.angle_deg    = (fs - (float)dev->config.abs_zero_offset)
                          * dev->config.abs_deg_per_count;

    dev->phy.dt_s         = dt_s;
    dev->phy.timestamp_us = now_us;
}

bool encoder_get_raw(const encoder_t* dev, encoder_raw_data_t* raw)
{
    if (!dev || !raw) return false;
    *raw = dev->raw;
    return true;
}

bool encoder_get_phy(const encoder_t* dev, encoder_phy_data_t* phy)
{
    if (!dev || !phy) return false;
    *phy = dev->phy;
    return true;
}

void encoder_set_zero_offset(encoder_t* dev, int16_t offset)
{
    if (!dev) return;
    dev->config.abs_zero_offset = offset;
}

void encoder_calibrate_zero(encoder_t* dev)
{
    if (!dev || !dev->abs_initialised) return;
    dev->config.abs_zero_offset = absolute_encoder_get_location();
    dev->prev_raw_s = (float)dev->config.abs_zero_offset;
    dev->turn_accum = 0.0f;
    dev->wrap_ready = true;
}
