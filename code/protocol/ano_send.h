/*
 * ano_send.h  —  ANO 协议发送端 (车载 → 上位机)
 *
 *  帧格式:
 *    帧头  | 本机地址 | 目标地址 | 功能码 |   数据长度   | 数据内容 | 和校验 | 附加校验
 *    HEAD | MY_ADDR | PC_ADDR |  ID   | LEN (小端)  |  DATA   |  SUM  |  ADD
 *    0xAB |  0xFD   |  0x11   |  1B   |  2B (u16)   |   nB    |  1B   |  1B
 *
 *  发送时调用对应 send_ANO_xxx() 函数, 内部打包后通过串口发出.
 */

#ifndef ANO_SEND_H_
#define ANO_SEND_H_

#ifdef __cplusplus
extern "C" {
#endif

#include <stdio.h>
#include <stdint.h>

/* ---- 地址定义 ---- */
#define FRAME_HEADER 0xAB       /* 帧头同步字节 */
#define MY_ADDR      0xFD       /* 本机地址 (车载端) */
#define PC_ADDR      0x11       /* 目标地址 (上位机) */

/* ---- 功能码枚举 ---- */
enum DATA_TYPE
{
    /* 0x01..0x0F: 传感器 / 状态数据 */
    imu_send = 0x01,            /* IMU 原始数据 (int16) */
    mag_tmp,                    /* 磁力计 + 温度 */
    euler,                      /* 欧拉角 (pitch, roll, yaw) */
    quaternion,                 /* 四元数 */
    height,                     /* 高度 (气压/附加/融合) */
    run_mode,                   /* 运行模式 */
    speed,                      /* NED 速度 */
    posXY,                      /* 二维位置 (N, E) */
    wind,                       /* 风速估计 */
    target_att,                 /* 目标姿态 */
    target_speed,               /* 目标速度 */
    return_message,             /* 返航信息 */
    votage_current,             /* 电压电流 */
    module_sta,                 /* 外部模块状态 */
    RGB,                        /* RGB 亮度输出 */

    /* 0x30..0x3F: 导航 / 定位数据 */
    GPS_out = 0x30,             /* GPS 定位 (lat/lon/height/vel/accuracy) */
    OF,                         /* 光流 */
    pos,                        /* 三维位置 (N, E, D) */

    /* 0x40..0x4F: 控制 / 高级数据 */
    remote_control = 0x40,      /* 遥控通道数据 (10ch, 20B) */
    ctrl_aux,                   /* 实时控制帧 (7ch, 14B) */
    imu_float,                  /* IMU float 数据 (7 × float, 28B) */
};

/* ---- 发送 API ---- */

/** 姿态输出 (pitch/roll/yaw, 度×100) */
void send_ANO_att(float pitch, float roll, float yaw, char sta);

/** NED 速度输出 (m/s ×100) */
void send_ANO_vel(float v_x, float v_y, float v_z);

/** 二维位置输出 (m ×100) */
void send_ANO_posXY(float p_N, float p_E);

/** IMU 原始数据输出 (int16 LSB) */
void send_ANO_imu(int16_t acc_x, int16_t acc_y, int16_t acc_z,
                  int16_t gyro_x, int16_t gyro_y, int16_t gyro_z,
                  int8_t shock_sta);

/** 高度输出 (气压/附加/融合, m ×100) */
void send_ANO_height(float ALT_BAR, float ALT_ADD, float ALT_FU, uint8_t ALT_STA);

/** 三维位置输出 (m ×1000) */
void send_ANO_pos(float p_N, float p_E, float p_D);

/** 磁力计 + 温度输出 */
void send_ANO_magandtemp(int16_t mag_x, int16_t mag_y, int16_t mag_z,
                         float temperature, uint8_t mag_sta);

/** GPS 定位输出 (lat/lon ×1e7, height m, vel m/s ×100, accuracy ×10) */
void send_ANO_gps(int8_t fix_sta, int8_t s_sum,
                  double latitude, double longitude, float height,
                  float* vel3, float* accuracy3);

/** 遥控通道输出 (10ch × int16 = 20B) */
void send_ANO_control(int16_t* c_data);

/** IMU float 数据输出 (7 × float = 28B) */
void send_ANO_imuf(float acc_x, float acc_y, float acc_z,
                   float gyro_x, float gyro_y, float gyro_z, float v_odom);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif
