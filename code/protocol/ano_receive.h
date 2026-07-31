/*
 * ano_receive.h  —  ANO 协议接收数据结构定义
 *
 *  创建日期:  2024-07-04
 *  作者:      666
 */

#ifndef CODE_ANO_ANO_RECEIVE_H_
#define CODE_ANO_ANO_RECEIVE_H_

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/* =========================================================================
 *  Control_administer  —  遥控通道注册表
 *
 *  每个指针若非 NULL, 则在收到遥控帧 (功能码 0x40 / 0x41) 时由
 *  control_unprase() 自动更新.
 *
 *  通过 ano_set_control_ch() 注册:
 *    通道 0 = THR        油门
 *    通道 1 = YAW        偏航/转角
 *    通道 2 = SPEED_L    左轮速度
 *    通道 3 = SPEED_R    右轮速度
 *    通道 4 = STEER      舵机角度
 *    通道 5 = VEL        速度
 *    通道 6 = OMEGA      角速度
 *    通道 7 = ODOM_X     里程计 X
 *    通道 8 = ODOM_Y     里程计 Y
 *    通道 9 = ODOM_THETA 里程计 θ
 * ========================================================================= */

typedef struct {

    // 控制量(接收自上位机)
    int16_t* THR;              /* 通道0: 油门*/
    int16_t* YAW;              /* 通道1: 偏航/转角*/

    // 状态量(发送给上位机)
    int16_t* SPEED_L;          /* 通道2: 左轮速度 */
    int16_t* SPEED_R;          /* 通道3: 右轮速度 */
    int16_t* STEER;            /* 通道4: 舵机角度 */

    int16_t* VEL;              /* 通道5: 速度数据 */
    int16_t* OMEGA;            /* 通道6: 角速度数据 */

    int16_t* ODOM_X;           /* 通道7: 里程计数据 */
    int16_t* ODOM_Y;           /* 通道8: 里程计数据 */
    int16_t* ODOM_THETA;       /* 通道9: 里程计数据 */

} Control_administer;

/* =========================================================================
 *  GPS_RE_struct  —  解析后的 GPS 定位数据
 * ========================================================================= */

typedef struct {
    int8_t  gps_sta;           /* 定位状态 */
    int8_t  s_sum;             /* 卫星数量 */
    double  lat;               /* 纬度  [deg] */
    double  lon;               /* 经度  [deg] */
    float   height;            /* 海拔高度  [m] */
    float   NED_vel[3];        /* NED 速度  [m/s] (北,东,地) */
    float   PDOP;              /* 位置精度因子 (原始值/2) */
    float   SACC;              /* 速度精度 */
    float   VACC;              /* 垂直精度 */
} GPS_RE_struct;

/* ---- 全局接收缓冲区 ---- */
extern GPS_RE_struct gps_re;
extern float         imu_ref[7];    /* IMU float 数据 (7 x float) */
extern int16_t       imu_re[6];     /* IMU int16 数据 (6 x int16) */
extern int16_t       vel_re[3];     /* 速度数据       (3 x int16) */

/* ---- API ---- */

/**
 * @brief 解析遥控帧 (功能码 0x40/0x41), 更新已注册的通道指针。
 *
 * @param payload_len 帧的 *有效载荷* 字节数 (= 帧头里的 LEN 字段, 不含帧头和校验)。
 *        每个通道 2 字节, 所以通道 n 需要 payload_len >= (n+1)*2 才会被写入;
 *        不足的通道保持原值。上位机只发油门+转角 (payload_len=4) 是合法的。
 */
void    control_unprase(unsigned char* data, uint16_t payload_len);

/** 帧校验 + 分发. 在串口接收回调中调用. length = 缓冲区里可读的字节数 */
void    ano_unprase(unsigned char* data, uint16_t length);

/**
 * @brief 帧头 + 地址 + Fletcher-8 校验。
 *
 * @param length      缓冲区里可读的字节数 (必须是 uint16: 帧最长 252 字节,
 *                    用 int8_t 会让 >=128 的帧变成负数而永远被拒)
 * @param payload_len [out] 校验通过时填入有效载荷长度; 失败时填 0. 可传 NULL
 * @return 1=通过, 0=失败
 */
uint8_t ano_check(unsigned char* data, uint16_t length, uint16_t* payload_len);

/** 注册通道指针. ch_num: 0=THR 1=YAW 2=SPEED_L 3=SPEED_R 4=STEER 5=VEL 6=OMEGA 7=ODOM_X 8=ODOM_Y 9=ODOM_THETA */
void    ano_set_control_ch(int16_t* data, uint8_t ch_num);

/**
 * @brief  累计收到的 *有效* 遥控帧数 (功能码 0x40, 校验通过后才递增).
 *
 * 单调递增, 溢出回绕. 上层用"两次读取之间是否变化"判断遥控链路是否在线.
 */
uint32_t ano_get_control_frames(void);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* CODE_ANO_ANO_RECEIVE_H_ */
