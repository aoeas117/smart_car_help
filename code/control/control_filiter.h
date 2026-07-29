#ifndef _FILITER_H_
#define _FILITER_H_

#include "control_common.h"

struct kalman_s
{
    float P[4];
    float R;
    float QA;
    float QB;

    float gyro;
    float angle;
    float bias;

    float K[2];
};

/* 一维卡尔曼 */
typedef struct {
    float x;  // 状态量
    float A;  // 状态外推方程：x(n)=A*x(n-1)+u(n),u(n)~N(0,q)
    float H;  // 观测量        z(n)=H*x(n)+w(n),w(n)~N(0,r)
    float q;  // 过程噪声
    float r;  // 测量噪声
    float p;  // 估计偏差
    float gain; // 卡尔曼增益
} kalman1_state;


float sliding_filter(float* buffer, uint8_t size, float new_value);
float average_filter(float* buffer, uint8_t size);

void  kalman_init(struct kalman_s* kalman,float QA,float QB,float R);
float kalman_filter(struct kalman_s* kalman,float gyro,float acc_angle,float dt);

void kalman1_init(kalman1_state *state, float init_x, float init_p,float init_q,float init_r);
float kalman1_filter(kalman1_state *state, float z_measure);
#endif
