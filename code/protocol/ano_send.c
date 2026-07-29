/*
 * ano_send.c  —  ANO 协议发送端实现 (车载 → 上位机)
 *
 *  所有 send_ANO_xxx() 函数将物理量打包为 ANO 帧并通过串口发出.
 *  内部统一调用 send_ANO_data() 完成组帧 + 校验 + 发送.
 *
 *  帧格式 (参考 Ano_SendData):
 *    帧头  | 本机地址 | 目标地址 | 功能码 |   数据长度   | 数据内容 | 和校验 | 附加校验
 *    HEAD | MY_ADDR | PC_ADDR |  ID   | LEN (小端)  |  DATA   |  SUM  |  ADD
 *    0xAB |  0xFD   |  0x11   |  1B   |  2B (u16)   |   nB    |  1B   |  1B
 *
 *  校验算法 (Fletcher-8):
 *    对 data[0]..data[flen+5] 逐字节:
 *      sumcheck += data[i]
 *      addcheck += sumcheck
 *    写入 data[flen+6] = sumcheck, data[flen+7] = addcheck
 *
 *  数据长度查找表:
 *    data_len1[0..14]: 功能码 0x01..0x0F 对应的有效载荷长度
 *    data_len2[0..2]:  功能码 0x30..0x32 对应的有效载荷长度
 *    data_len3[0..2]:  功能码 0x40..0x42 对应的有效载荷长度
 */

#include "zf_driver_uart.h"
#include "ano_send.h"

/* ---- 有效载荷长度查找表 ---- */

/* 功能码 0x01..0x0F: 共 15 项 */
static const int16_t data_len1[] = {13, 9, 7, 9, 13, 5, 6, 8, 4, 6, 6, 4, 4, 4, 4};

/* 功能码 0x30..0x32: 共 3 项 */
static const int16_t data_len2[] = {23, 6, 12};

/* 功能码 0x40..0x42: 共 3 项 */
static const int16_t data_len3[] = {20, 14, 28};

/* =========================================================================
 *  send_ANO_data  —  底层组帧 + 校验 + 发送
 *
 *  参数:
 *    type: 功能码 (DATA_TYPE 枚举)
 *    dat:  有效载荷数据缓冲区
 *
 *  帧总长度 = 8 (帧头+地址+功能码+长度+校验) + 有效载荷长度
 * ========================================================================= */

void send_ANO_data(enum DATA_TYPE type, int8_t* dat)
{
    char    data[40];
    int16_t paylen;

    /* ---- 1. 帧头 + 地址 + 功能码 ---- */
    data[0] = FRAME_HEADER;          /* 帧头 0xAB */
    data[1] = MY_ADDR;               /* 本机地址 */
    data[2] = PC_ADDR;               /* 目标地址 (上位机) */
    data[3] = (char)type;            /* 功能码 */

    /* ---- 2. 查找有效载荷长度 ---- */
    if (type <= 15)
        paylen = data_len1[type - 1];
    else if (type < 0x40)
        paylen = data_len2[type - 0x30];
    else
        paylen = data_len3[type - 0x40];

    data[4] = (char)(paylen & 0x00FF);        /* 长度低字节 (小端) */
    data[5] = (char)(paylen >> 8);             /* 长度高字节 */

    /* ---- 3. 拷贝有效载荷 ---- */
    for (int16_t i = 0; i < paylen; i++) {
        data[6 + i] = dat[i];
    }

    /* ---- 4. Fletcher-8 校验 ---- */
    uint8_t sumcheck = 0;
    uint8_t addcheck = 0;
    for (uint16_t i = 0; i < (uint16_t)(paylen + 6); i++) {
        sumcheck += data[i];
        addcheck += sumcheck;
    }
    data[paylen + 6] = (char)sumcheck;
    data[paylen + 7] = (char)addcheck;

    /* ---- 5. 串口发送 ---- */
    uart_write_buffer(UART_2, (uint8_t*)data, (uint16_t)(paylen + 8));
}

/* =========================================================================
 *  send_ANO_att  —  欧拉角姿态输出
 *
 *  有效载荷: 7 字节
 *    [0..1] pitch × 100  (int16 LE)
 *    [2..3] roll  × 100  (int16 LE)
 *    [4..5] yaw   × 100  (int16 LE, 0~360° → -180~+180°)
 *    [6]    融合状态 (0=未融合, 1=已融合)
 * ========================================================================= */

void send_ANO_att(float pitch, float roll, float yaw, char sta)
{
    int8_t  data[7];
    int16_t temp;

    temp = (int16_t)(pitch * 100.0f);
    data[0] = (int8_t)(temp & 0x00FF);
    data[1] = (int8_t)((temp & 0xFF00) >> 8);

    temp = (int16_t)(roll * 100.0f);
    data[2] = (int8_t)(temp & 0x00FF);
    data[3] = (int8_t)((temp & 0xFF00) >> 8);

    /* yaw 归一化到 [-180, 180] 范围 */
    if (yaw > 180.0f)
        temp = (int16_t)((yaw - 360.0f) * 100.0f);
    else
        temp = (int16_t)(yaw * 100.0f);
    data[4] = (int8_t)(temp & 0x00FF);
    data[5] = (int8_t)((temp & 0xFF00) >> 8);

    data[6] = sta;

    send_ANO_data(euler, data);
}

/* =========================================================================
 *  send_ANO_vel  —  NED 速度输出
 *
 *  有效载荷: 6 字节
 *    [0..1] v_north × 100  (int16 LE, cm/s)
 *    [2..3] v_east  × 100
 *    [4..5] v_down  × 100
 * ========================================================================= */

void send_ANO_vel(float v_x, float v_y, float v_z)
{
    int8_t  data[6];
    int16_t temp;

    temp = (int16_t)(v_x * 100.0f);
    data[0] = (int8_t)(temp & 0x00FF);
    data[1] = (int8_t)((temp & 0xFF00) >> 8);

    temp = (int16_t)(v_y * 100.0f);
    data[2] = (int8_t)(temp & 0x00FF);
    data[3] = (int8_t)((temp & 0xFF00) >> 8);

    temp = (int16_t)(v_z * 100.0f);
    data[4] = (int8_t)(temp & 0x00FF);
    data[5] = (int8_t)((temp & 0xFF00) >> 8);

    send_ANO_data(speed, data);
}

/* =========================================================================
 *  send_ANO_posXY  —  二维位置输出
 *
 *  有效载荷: 8 字节
 *    [0..3] p_North × 100  (int32 LE, cm)
 *    [4..7] p_East  × 100  (int32 LE, cm)
 * ========================================================================= */

void send_ANO_posXY(float p_N, float p_E)
{
    int8_t  data[8];
    int32_t temp;

    temp = (int32_t)(p_N * 100.0f);
    data[0] = (int8_t)(temp & 0x000000FF);
    data[1] = (int8_t)((temp & 0x0000FF00) >> 8);
    data[2] = (int8_t)((temp & 0x00FF0000) >> 16);
    data[3] = (int8_t)((temp & 0xFF000000) >> 24);

    temp = (int32_t)(p_E * 100.0f);
    data[4] = (int8_t)(temp & 0x000000FF);
    data[5] = (int8_t)((temp & 0x0000FF00) >> 8);
    data[6] = (int8_t)((temp & 0x00FF0000) >> 16);
    data[7] = (int8_t)((temp & 0xFF000000) >> 24);

    send_ANO_data(posXY, data);
}

/* =========================================================================
 *  send_ANO_imu  —  IMU 原始 int16 数据输出
 *
 *  有效载荷: 13 字节
 *    [ 0.. 5] accel  XYZ  (int16 LE, LSB)
 *    [ 6..11] gyro   XYZ  (int16 LE, LSB)
 *    [12]     震动状态
 * ========================================================================= */

void send_ANO_imu(int16_t acc_x, int16_t acc_y, int16_t acc_z,
                  int16_t gyro_x, int16_t gyro_y, int16_t gyro_z,
                  int8_t shock_sta)
{
    int8_t data[13];

    data[0]  = (int8_t)(acc_x & 0x00FF);
    data[1]  = (int8_t)((acc_x & 0xFF00) >> 8);
    data[2]  = (int8_t)(acc_y & 0x00FF);
    data[3]  = (int8_t)((acc_y & 0xFF00) >> 8);
    data[4]  = (int8_t)(acc_z & 0x00FF);
    data[5]  = (int8_t)((acc_z & 0xFF00) >> 8);

    data[6]  = (int8_t)(gyro_x & 0x00FF);
    data[7]  = (int8_t)((gyro_x & 0xFF00) >> 8);
    data[8]  = (int8_t)(gyro_y & 0x00FF);
    data[9]  = (int8_t)((gyro_y & 0xFF00) >> 8);
    data[10] = (int8_t)(gyro_z & 0x00FF);
    data[11] = (int8_t)((gyro_z & 0xFF00) >> 8);

    data[12] = shock_sta;

    send_ANO_data(imu_send, data);
}

/* =========================================================================
 *  send_ANO_height  —  高度数据输出
 *
 *  有效载荷: 13 字节
 *    [ 0.. 3] 气压计高度   × 100  (int32 LE, cm)
 *    [ 4.. 7] 附加传感器高度 × 100  (int32 LE, cm)
 *    [ 8..11] 融合对地高度   × 100  (int32 LE, cm)
 *    [12]     融合状态
 * ========================================================================= */

void send_ANO_height(float ALT_BAR, float ALT_ADD, float ALT_FU, uint8_t ALT_STA)
{
    int8_t  data[13];
    int32_t temp;

    temp = (int32_t)(ALT_BAR * 100.0f);
    data[0] = (int8_t)(temp & 0x000000FF);
    data[1] = (int8_t)((temp & 0x0000FF00) >> 8);
    data[2] = (int8_t)((temp & 0x00FF0000) >> 16);
    data[3] = (int8_t)((temp & 0xFF000000) >> 24);

    temp = (int32_t)(ALT_ADD * 100.0f);
    data[4] = (int8_t)(temp & 0x000000FF);
    data[5] = (int8_t)((temp & 0x0000FF00) >> 8);
    data[6] = (int8_t)((temp & 0x00FF0000) >> 16);
    data[7] = (int8_t)((temp & 0xFF000000) >> 24);

    temp = (int32_t)(ALT_FU * 100.0f);
    data[8]  = (int8_t)(temp & 0x000000FF);
    data[9]  = (int8_t)((temp & 0x0000FF00) >> 8);
    data[10] = (int8_t)((temp & 0x00FF0000) >> 16);
    data[11] = (int8_t)((temp & 0xFF000000) >> 24);

    data[12] = (int8_t)ALT_STA;

    send_ANO_data(height, data);
}

/* =========================================================================
 *  send_ANO_pos  —  三维位置输出
 *
 *  有效载荷: 12 字节
 *    [0..3] p_North × 1000  (int32 LE, mm)
 *    [4..7] p_East  × 1000  (int32 LE, mm)
 *    [8..11] p_Down  × 1000  (int32 LE, mm)
 * ========================================================================= */

void send_ANO_pos(float p_N, float p_E, float p_D)
{
    int8_t  data[12];
    int32_t temp;

    temp = (int32_t)(p_N * 1000.0f);
    data[0] = (int8_t)(temp & 0x000000FF);
    data[1] = (int8_t)((temp & 0x0000FF00) >> 8);
    data[2] = (int8_t)((temp & 0x00FF0000) >> 16);
    data[3] = (int8_t)((temp & 0xFF000000) >> 24);

    temp = (int32_t)(p_E * 1000.0f);
    data[4] = (int8_t)(temp & 0x000000FF);
    data[5] = (int8_t)((temp & 0x0000FF00) >> 8);
    data[6] = (int8_t)((temp & 0x00FF0000) >> 16);
    data[7] = (int8_t)((temp & 0xFF000000) >> 24);

    temp = (int32_t)(p_D * 1000.0f);
    data[8]  = (int8_t)(temp & 0x000000FF);
    data[9]  = (int8_t)((temp & 0x0000FF00) >> 8);
    data[10] = (int8_t)((temp & 0x00FF0000) >> 16);
    data[11] = (int8_t)((temp & 0xFF000000) >> 24);

    send_ANO_data(pos, data);
}

/* =========================================================================
 *  send_ANO_magandtemp  —  磁力计 + 温度输出
 *
 *  有效载荷: 9 字节
 *    [0..1] mag_x       (int16 LE, LSB)
 *    [2..3] mag_y       (int16 LE, LSB)
 *    [4..5] mag_z       (int16 LE, LSB)
 *    [6..7] temperature × 10  (int16 LE, 0.1°C)
 *    [8]    磁力计融合状态
 * ========================================================================= */

void send_ANO_magandtemp(int16_t mag_x, int16_t mag_y, int16_t mag_z,
                         float temperature, uint8_t mag_sta)
{
    int8_t data[9] = {0};

    data[0] = (int8_t)(mag_x & 0x00FF);
    data[1] = (int8_t)((mag_x & 0xFF00) >> 8);
    data[2] = (int8_t)(mag_y & 0x00FF);
    data[3] = (int8_t)((mag_y & 0xFF00) >> 8);
    data[4] = (int8_t)(mag_z & 0x00FF);
    data[5] = (int8_t)((mag_z & 0xFF00) >> 8);

    int16_t temp = (int16_t)(temperature * 10.0f);
    data[6] = (int8_t)(temp & 0x00FF);
    data[7] = (int8_t)((temp & 0xFF00) >> 8);

    data[8] = (int8_t)mag_sta;

    send_ANO_data(mag_tmp, data);
}

/* =========================================================================
 *  send_ANO_gps  —  GPS 定位数据输出
 *
 *  有效载荷: 23 字节
 *    [ 0]    定位状态 (fix_sta)
 *    [ 1]    卫星数量 (s_sum)
 *    [ 2.. 5] 纬度 × 1e7  (int32 LE)
 *    [ 6.. 9] 经度 × 1e7  (int32 LE)
 *    [10..13] 海拔高度     (float, 4 字节)
 *    [14..19] NED 速度 × 100  (3 × int16 LE, cm/s)
 *    [20..22] 精度: PDOP/VACC/SACC × 10  (uint8 × 3, 限幅 0~200)
 * ========================================================================= */

void send_ANO_gps(int8_t fix_sta, int8_t s_sum,
                  double latitude, double longitude, float height,
                  float* vel3, float* accuracy3)
{
    int8_t data[23] = {0};

    data[0] = fix_sta;
    data[1] = s_sum;

    /* 经纬度: double → int32 (×1e7, 小端) */
    int32_t temp = (int32_t)(latitude * 10000000.0);
    data[2] = (int8_t)(temp & 0x000000FF);
    data[3] = (int8_t)((temp & 0x0000FF00) >> 8);
    data[4] = (int8_t)((temp & 0x00FF0000) >> 16);
    data[5] = (int8_t)((temp & 0xFF000000) >> 24);

    temp = (int32_t)(longitude * 10000000.0);
    data[6] = (int8_t)(temp & 0x000000FF);
    data[7] = (int8_t)((temp & 0x0000FF00) >> 8);
    data[8] = (int8_t)((temp & 0x00FF0000) >> 16);
    data[9] = (int8_t)((temp & 0xFF000000) >> 24);

    /* 高度: float → 4 字节 (保持 IEEE754 二进制表示) */
    char* p = (char*)&height;
    data[10] = *p;
    data[11] = *(p + 1);
    data[12] = *(p + 2);
    data[13] = *(p + 3);

    /* NED 速度: m/s → int16 cm/s (小端) */
    for (int i = 0; i < 3; i++) {
        int16_t velcm = (int16_t)(vel3[i] * 100.0f);
        data[14 + i * 2]     = (int8_t)(velcm & 0x00FF);
        data[14 + i * 2 + 1] = (int8_t)((velcm & 0xFF00) >> 8);
    }

    /* 精度: ×10, 限幅 0~200 (超出表示不可靠) */
    for (int i = 0; i < 3; i++) {
        int32_t acc = (int32_t)(accuracy3[i] * 10.0f);
        if (acc > 200 || acc < 0)
            acc = 200;
        data[20 + i] = (int8_t)acc;
    }

    send_ANO_data(GPS_out, data);
}

/* =========================================================================
 *  send_ANO_control  —  遥控通道数据输出
 *
 *  有效载荷: 20 字节 (10 通道 × int16 LE)
 *    CH0=ROL  CH1=PIT  CH2=THR  CH3=YAW  CH4..9=AUX1..6
 * ========================================================================= */

void send_ANO_control(int16_t* c_data)
{
    int8_t data[20] = {0};
    memcpy(data, c_data, sizeof(data));
    send_ANO_data(remote_control, data);
}

/* =========================================================================
 *  send_ANO_imuf  —  IMU float 数据输出
 *
 *  有效载荷: 28 字节 (7 × float, IEEE754 LE)
 *    acc_x, acc_y, acc_z, gyro_x, gyro_y, gyro_z, v_odom
 * ========================================================================= */

void send_ANO_imuf(float acc_x, float acc_y, float acc_z,
                   float gyro_x, float gyro_y, float gyro_z, float v_odom)
{
    float  temp[] = {acc_x, acc_y, acc_z, gyro_x, gyro_y, gyro_z, v_odom};
    int8_t* data  = (int8_t*)temp;
    send_ANO_data(imu_float, data);
}
