#include <control_filiter.h>

// 滑动滤波器哦
float sliding_filter(float* buffer, uint8_t size, float new_value)
{
    float sum = 0;
    for (uint8_t i = size - 1; i > 0; i--)
    {
        buffer[i] = buffer[i - 1];
        sum += buffer[i];
    }
    buffer[0] = new_value;
    sum += new_value;
    return sum / size;
}

// 均值滤波
float average_filter(float* buffer, uint8_t size)
{
    float sum = 0;
    for (uint8_t i = 0; i < size; i++)
    {
        sum += buffer[i];
    }
    return sum / size;
}

// 卡尔曼滤波器
void kalman_init(struct kalman_s* kalman,float QA,float QB,float R)
{
    // 初始化噪声因数
    kalman->QA = QA;
    kalman->QB = QB;
    kalman->R = R;

    // 初始化协方差阵
    kalman->P[0] = 1;
    kalman->P[1] = 0;
    kalman->P[2] = 0;
    kalman->P[3] = 1;
}

float kalman_filter(struct kalman_s* kalman,float gyro,float acc_angle,float dt)
{
    float S,E;
    // 预测状态
    kalman->gyro = gyro - kalman->bias;
    kalman->angle += dt * kalman->gyro;

    // 预测协方差阵
    kalman->P[0] += dt * (dt * kalman->P[3] - kalman->P[1] - kalman->P[2] + kalman->QA);
    kalman->P[1] -= dt * kalman->P[3];
    kalman->P[2] -= dt * kalman->P[3];
    kalman->P[3] += kalman->QB * dt;

    // 计算卡尔曼增益
    S = kalman->P[0] + kalman->R;
    kalman->K[0] = kalman->P[0] / S;
    kalman->K[1] = kalman->P[2] / S;

    // 更新状态
    E = acc_angle - kalman->angle;
    kalman->angle += kalman->K[0] * E;
    kalman->bias  += kalman->K[1] * E;

    // 更新协方差阵
    kalman->P[0] -= kalman->K[0] * kalman->P[0];
    kalman->P[1] -= kalman->K[0] * kalman->P[1];
    kalman->P[2] -= kalman->K[1] * kalman->P[0];
    kalman->P[3] -= kalman->K[1] * kalman->P[1];

    return kalman->angle;
}

// 一维卡尔曼滤波初始化
void kalman1_init(kalman1_state *state, float init_x, float init_p,float init_q,float init_r)
{
    state->x = init_x;
    state->p = init_p;
    state->A = 1;
    state->H = 1;
    state->q = init_q;//2e2;//10e-6;
    state->r = init_r;//5e2;//10e-5;
}

// 一维卡尔曼滤波
float kalman1_filter(kalman1_state *state, float z_measure)
{
    //状态外推方程
    state->x = state->A * state->x;
    //协方差外推方程： p(n|n-1)=A^2*p(n-1|n-1)+q
    state->p = state->A * state->A * state->p + state->q;

    //卡尔曼增益方程
    state->gain = state->p * state->H / (state->p * state->H * state->H + state->r);
    //状态更新方程
    state->x = state->x + state->gain * (z_measure - state->H * state->x);
    //协方差外推方程
    state->p = (1 - state->gain * state->H) * state->p;

    return state->x;
}
