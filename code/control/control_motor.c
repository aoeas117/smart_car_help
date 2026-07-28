/**********************************************************************************************************************
 * \file control_motor.c
 * \brief DC motor & servo PWM driver implementation (zf_driver PWM + GPIO).
 *
 * Each motor channel outputs a PWM signal whose duty cycle is proportional
 * to the commanded effort.  A neutral (zero) duty offset is added so that
 * signed duty values map directly to the hardware timer compare register.
 *
 * Optional per-channel filtering (sliding-window or first-order low-pass)
 * is applied before clamping and writing to hardware.
 *
 * \copyright BSD 3-Clause
 *********************************************************************************************************************/

#include "control_motor.h"
#include "zf_driver_gpio.h"
#include "zf_driver_pwm.h"
#include <string.h>

/* =========================================================================
 * 2. Static Helper 鈥� Channel Metadata Lookup
 * ========================================================================= */

typedef struct {
    uint32_t en_pin;        /* EN  GPIO pin        */
    uint32_t pwm_ph;        /* PWM channel handle  */
    uint32_t pwm_freq;      /* PWM frequency [Hz]  */
    int32_t  duty_zero;     /* Neutral duty offset */
    int32_t  duty_max;      /* Clamp ceiling       */
} motor_ch_info_t;

static const motor_ch_info_t* ch_info(motor_channel_t ch, const motor_t* dev)
{
    static motor_ch_info_t info;
    memset(&info, 0, sizeof(info));

    /* All three channels are identical DC motors.
     * Same PWM freq, same zero offset, same duty range.
     * Only the pin assignments differ. */
    info.pwm_freq  = dev->config.pwm_freq_hz;
    info.duty_zero = dev->config.duty_zero;
    info.duty_max  = dev->config.duty_max;

    switch (ch) {
    case MOTOR_CH_LEFT:
        info.en_pin = MOTOR_DRV_L_EN;
        info.pwm_ph = MOTOR_DRV_L_PH;
        break;
    case MOTOR_CH_RIGHT:
        info.en_pin = MOTOR_DRV_R_EN;
        info.pwm_ph = MOTOR_DRV_R_PH;
        break;
    case MOTOR_CH_SERVO:
        info.en_pin = STEER_DRV_EN;
        info.pwm_ph = STEER_DRV_PH;
        break;
    default:
        break;
    }
    return &info;
}

/* =========================================================================
 * 3. Static Helper 鈥� Per-Channel Filtering
 * ========================================================================= */

/**
 * @brief Apply configured filter to a raw duty value for one channel.
 * @returns Filtered (but not yet clamped) duty value.
 */
static int32_t apply_filter(motor_t* dev, motor_channel_t ch, int32_t raw)
{
    const motor_filter_config_t* fcfg = &dev->config.filter[ch];

    if (fcfg->filter_type == MOTOR_FILTER_NONE) {
        return raw;
    }

    float val = (float)raw;
    float result = val;

    if (fcfg->filter_type == MOTOR_FILTER_SLIDING) {
        /* ---- Sliding-window moving average ---- */
        uint8_t  win = fcfg->filter_window;
        float*   buf = dev->filter_buf[ch];
        uint8_t* idx = &dev->filter_idx[ch];

        if (win < 2) return raw;
        if (win > 8) win = 8;   /* buffer hard-cap */

        buf[*idx] = val;
        *idx = (*idx + 1) % win;

        float sum = 0.0f;
        for (uint8_t i = 0; i < win; i++) sum += buf[i];
        result = sum / (float)win;
    }
    else if (fcfg->filter_type == MOTOR_FILTER_LOWPASS) {
        /* ---- First-order IIR: y[n] = 伪路y[n-1] + (1-伪)路x[n] ---- */
        float alpha = fcfg->filter_alpha;
        float last  = dev->filter_last[ch];
        result = last * alpha + val * (1.0f - alpha);
    }

    dev->filter_last[ch] = result;
    return (int32_t)result;
}

/* =========================================================================
 * 4. Static Helper 鈥� Clamp
 * ========================================================================= */

static inline int32_t clamp_duty(int32_t val, int32_t limit)
{
    if (val >  limit) return  limit;
    if (val < -limit) return -limit;
    return val;
}

/* =========================================================================
 * 5. Default Configuration
 * ========================================================================= */

static const motor_config_t kDefaultConfig = {
    .pwm_freq_hz = MOTOR_DRV_FRE,
    .duty_zero   = MOTOR_DRV_ZERO_PH,
    .duty_max    = MOTOR_DRV_OUTMAX,
    .filter = {
        [MOTOR_CH_LEFT]  = { .filter_type = MOTOR_FILTER_NONE, .filter_window = 4, .filter_alpha = 0.0f },
        [MOTOR_CH_RIGHT] = { .filter_type = MOTOR_FILTER_NONE, .filter_window = 4, .filter_alpha = 0.0f },
        [MOTOR_CH_SERVO] = { .filter_type = MOTOR_FILTER_NONE, .filter_window = 4, .filter_alpha = 0.0f },
    },
};

/* =========================================================================
 * 6. API Implementation
 * ========================================================================= */

 /**
  * @brief 初始化电机驱动器
  * 
  * @param dev      电机设备指针
  * @param config   电机配置指针，如果为 NULL，则使用默认配置
  * @return true    初始化成功
  * @return false   初始化失败
  */
bool motor_init(motor_t* dev, const motor_config_t* config)
{
    if (!dev) return false;

    /* ---- Load configuration (NULL = use defaults) ---- */
    if (config) dev->config = *config;
    else        dev->config = kDefaultConfig;

    /* ---- Zero all runtime state ---- */
    memset(dev->filter_buf,  0, sizeof(dev->filter_buf));
    memset(dev->filter_idx,  0, sizeof(dev->filter_idx));
    memset(dev->filter_last, 0, sizeof(dev->filter_last));
    memset(&dev->output,     0, sizeof(dev->output));

    /* ---- PWM: all 3 channels use the same freq + zero offset ---- */
    pwm_init(MOTOR_DRV_L_PH, dev->config.pwm_freq_hz, dev->config.duty_zero);
    pwm_init(MOTOR_DRV_R_PH, dev->config.pwm_freq_hz, dev->config.duty_zero);
    pwm_init(STEER_DRV_PH,   dev->config.pwm_freq_hz, dev->config.duty_zero);

    /* ---- GPIO: EN pins, active high, push-pull ---- */
    gpio_init(MOTOR_DRV_L_EN, GPO, GPIO_HIGH, GPO_PUSH_PULL);
    gpio_init(MOTOR_DRV_R_EN, GPO, GPIO_HIGH, GPO_PUSH_PULL);
    gpio_init(STEER_DRV_EN,   GPO, GPIO_HIGH, GPO_PUSH_PULL);

    /* 2. 显式使能三路电机 (必须在 motor_init 之后) */
    motor_enable(dev, MOTOR_CH_LEFT);
    motor_enable(dev, MOTOR_CH_RIGHT);
    motor_enable(dev, MOTOR_CH_SERVO);

    return true;
}

/**
 * @brief 输出电机控制信号
 * 
 * @param dev 电机设备指针
 */
void motor_output(motor_t* dev)
{
    if (!dev) return;

    /** Walk each channel: filter -> clamp -> write hardware */
    for (uint8_t i = 0; i < MOTOR_CH_MAX; i++) {
        motor_channel_t       ch  = (motor_channel_t)i;
        const motor_ch_info_t* ci  = ch_info(ch, dev);
        int32_t raw   = dev->output.duty[i];
        int32_t filt  = apply_filter(dev, ch, raw);
        int32_t clamp = clamp_duty(filt, ci->duty_max);
        dev->output.duty[i] = clamp;                       /* store post-filter value */

        pwm_set_duty(ci->pwm_ph, clamp + ci->duty_zero);   /* offset to hardware      */
    }
}

/**
 * @brief 设置电机占空比
 * 
 * @param dev  电机设备指针
 * @param ch   电机通道
 * @param duty 占空比
 */
void motor_set_duty(motor_t* dev, motor_channel_t ch, int32_t duty)
{
    const motor_ch_info_t* ci;
    if (!dev || ch >= MOTOR_CH_MAX) return;

    /* Auto-clamp input to per-channel limit */
    ci = ch_info(ch, dev);
    if (duty >  ci->duty_max) duty =  ci->duty_max;
    if (duty < -ci->duty_max) duty = -ci->duty_max;

    dev->output.duty[ch] = duty;
}

/**
 * @brief 设置所有电机的占空比
 * 
 * @param dev       电机设备指针
 * @param duty_l    左侧电机占空比
 * @param duty_r    右侧电机占空比
 * @param duty_s    舵机占空比
 */
void motor_set_all(motor_t* dev, int32_t duty_l, int32_t duty_r, int32_t duty_s)
{
    if (!dev) return;

    /* Delegate to motor_set_duty for per-channel clamping */
    motor_set_duty(dev, MOTOR_CH_LEFT,  - duty_l);  // 取负，调整电机极性
    motor_set_duty(dev, MOTOR_CH_RIGHT, - duty_r);  // 取负，调整电机极性
    motor_set_duty(dev, MOTOR_CH_SERVO, duty_s);
}


/**
 * @brief 设置电机的标准化占空比
 * 
 * @param dev   电机设备指针
 * @param ch    电机通道
 * @param norm  标准化占空比，范围为 [-1.0, 1.0]
 */
void motor_set_normalized(motor_t* dev, motor_channel_t ch, float norm)
{
    const motor_ch_info_t* ci;
    if (!dev || ch >= MOTOR_CH_MAX) return;

    ci = ch_info(ch, dev);

    /* Clamp normalised input */
    if (norm >  1.0f) norm =  1.0f;
    if (norm < -1.0f) norm = -1.0f;

    motor_set_duty(dev, ch, (int32_t)(norm * (float)ci->duty_max));
}

/**
 * @brief 设置所有电机的标准化占空比
 * 
 * @param dev       电机设备指针
 * @param norm_l    左侧电机标准化占空比
 * @param norm_r    右侧电机标准化占空比
 * @param norm_s    舵机标准化占空比
 */
void motor_set_all_normalized(motor_t* dev, float norm_l, float norm_r, float norm_s)
{
    if (!dev) return;
    motor_set_normalized(dev, MOTOR_CH_LEFT,  norm_l);
    motor_set_normalized(dev, MOTOR_CH_RIGHT, norm_r);
    motor_set_normalized(dev, MOTOR_CH_SERVO, norm_s);
}

int32_t motor_get_output_duty(const motor_t* dev, motor_channel_t ch)
{
    if (!dev || ch >= MOTOR_CH_MAX) return 0;
    return dev->output.duty[ch];
}

int32_t motor_get_hw_duty(const motor_t* dev, motor_channel_t ch)
{
    const motor_ch_info_t* ci;
    if (!dev || ch >= MOTOR_CH_MAX) return 0;
    ci = ch_info(ch, dev);
    return dev->output.duty[ch] + ci->duty_zero;
}

void motor_enable(motor_t* dev, motor_channel_t ch)
{
    if (!dev || ch >= MOTOR_CH_MAX) return;
    /* Force GPIO output mode (undoes any EXTI/alternate-function override
     * from system_start() that may have reconfigured the EN pin as input) */
    gpio_init(ch_info(ch, dev)->en_pin, GPO, GPIO_HIGH, GPO_PUSH_PULL);
}

void motor_disable(motor_t* dev, motor_channel_t ch)
{
    if (!dev || ch >= MOTOR_CH_MAX) return;
    const motor_ch_info_t* ci = ch_info(ch, dev);
    dev->output.duty[ch] = 0;
    pwm_set_duty(ci->pwm_ph, ci->duty_zero);
    gpio_low(ci->en_pin);
}
