#ifndef _FUZZY_PID_H
#define _FUZZY_PID_H

#include "control_pid.h"

// 模糊控制
typedef struct{
    float error_now;   // 误差
    float error_pre;   // 上一次误差
    float error_det;   // 微分项

    float error_now_max;
    float error_now_min;
    float error_det_max;
    float error_det_min;

    float error_now_mapped; // 模糊化误差
    float error_det_mapped; // 模糊化误差微分

    float kp_min,kp_max;    // 比例项范围
    float ki_min,ki_max;    // 积分项范围
    float kd_min,kd_max;    // 微分项范围

    float *kp,*ki,*kd;    // 修改系数地址

    float now_gardmembership[2];           // 隶属度
    unsigned int now_gard_index[2];        // 索引
    float det_gardmembership[2];           // 隶属度
    unsigned int det_gard_index[2];        // 索引
}Fuzzy_t;

void fuzzification(Fuzzy_t* fuzzy,float error);
void defuzzification(Fuzzy_t* fuzzy);
void Fuzzy_init(Fuzzy_t* fuzzy, PID_t* pid,float now_max, float now_min, float det_max, float det_min,
                float kp_max, float kp_min, float ki_max, float ki_min, float kd_max, float kd_min);

#endif
