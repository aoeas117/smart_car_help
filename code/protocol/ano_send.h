#ifndef ANO_SEND_H_
#define ANO_SEND_H_

#ifdef __cplusplus
extern "C" {
#endif

#include <stdio.h>
#include <stdint.h>

#define FRAME_HEADER 0xAB
#define MY_ADDR 0xFD
#define PC_ADDR 0x11

enum DATA_TYPE
{
    imu_send = 0x01, // IMU原始数据
    mag_tmp,         // 磁力计和温度数据
    euler,           // 动态欧拉角数据
    quaternion,      // 动态四元数数据
    height,          // 高度数据
    run_mode,        // 运行模式数据
    speed,           // 速度信息 (cm/s)
    posXY,           // 位置信息 (cm)
    wind,            // 风速 (cm/s)
    target_att,      // 目标姿态
    target_speed,    // 目标速度 (cm/s)
    return_message,  // 返回消息
    votage_current,  // 电压和电流 (V 和 A)
    module_sta,      // 模块状态
    RGB,             // RGB灯状态
    GPS_out = 0x30,  // GPS原始数据
    OF,              // 光流数据
    pos,             // 位置信息
    remote_control = 0x40, // 遥控数据
    ctrl_aux,        // 实时控制帧
    imu_float,       // 浮点型IMU数据
};

void send_ANO_att(float pitch, float roll, float yaw, char sta); // 发送姿态数据
void send_ANO_vel(float v_x, float v_y, float v_z);              // 发送速度数据
void send_ANO_posXY(float p_N, float p_E);                       // 发送XY平面位置信息
void send_ANO_imu(int16_t acc_x, int16_t acc_y, int16_t acc_z, int16_t gyro_x, int16_t gyro_y, int16_t gyro_z, int8_t shock_sta); // 发送IMU数据
void send_ANO_height(float ALT_BAR, float ALT_ADD, float ALT_FU, uint8_t ALT_STA); // 发送高度数据
void send_ANO_pos(float p_N, float p_E, float p_D);              // 发送位置信息
void send_ANO_magandtemp(int16_t mag_x, int16_t mag_y, int16_t mag_z, float temperature, uint8_t mag_sta); // 发送磁力计和温度数据
void send_ANO_gps(int8_t fix_sta, int8_t s_sum, double latitude, double longitude, float height, float *vel3, float *accuracy3); // 发送GPS数据
void send_ANO_control(int16_t *c_data);                          // 发送控制数据
void send_ANO_imuf(float acc_x, float acc_y, float acc_z, float gyro_x, float gyro_y, float gyro_z, float v_odom); // 发送浮点型IMU数据

#ifdef __cplusplus
} /*extern "C"*/
#endif

#endif
