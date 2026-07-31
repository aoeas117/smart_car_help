#ifndef STUB_ENC_H
#define STUB_ENC_H
#include <stdint.h>
typedef enum { TIM4_ENCODER, TIM5_ENCODER } encoder_index_enum;
typedef enum { TIM4_ENCODER_CH1_P02_8, TIM5_ENCODER_CH1_P10_3 } encoder_channel1_enum;
typedef enum { TIM4_ENCODER_CH2_P00_9, TIM5_ENCODER_CH2_P10_1 } encoder_channel2_enum;
void encoder_quad_init(encoder_index_enum, encoder_channel1_enum, encoder_channel2_enum);
int16_t encoder_get_count(encoder_index_enum);
void encoder_clear_count(encoder_index_enum);
#endif
