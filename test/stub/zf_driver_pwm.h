#ifndef STUB_PWM_H
#define STUB_PWM_H
#include <stdint.h>
typedef enum { ATOM3_CH3_P00_12, ATOM0_CH6_P02_6, ATOM2_CH3_P15_0 } pwm_channel_enum;
void pwm_init(pwm_channel_enum, uint32_t, uint32_t);
void pwm_set_duty(pwm_channel_enum, uint32_t);
#endif
