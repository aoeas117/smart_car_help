/*
 * ano_receive.c  —  ANO 协议接收解析库 (车载端)
 *
 *  创建日期:  2024-07-03
 *  作者:      666
 *
 * 帧格式 (对应 ano_base.c Ano_SendData):
 *   帧头  | 源地址 | 目标地址 | 功能码 |  数据长度   | 数据内容 | 和校验 | 附加校验
 *   HEAD | S_ADDR | D_ADDR  |  ID   | LEN (小端)  |  DATA   |  SUM  |  ADD
 *   0xAB |  0x08  | MY_ADDR |  1B   |  2B  (u16)  |   nB    |  1B   |  1B
 *     0      1        2        3       4     5      6..5+n   6+n     7+n
 *
 * 校验算法 (Fletcher-8):
 *   sumcheck += data[i]        对 i = 0 .. flen+5
 *   addcheck += sumcheck       对 i = 0 .. flen+5
 *   若 sumcheck == data[flen+6] 且 addcheck == data[flen+7], 则校验通过
 *
 * 使用方式:
 *   1. ano_set_control_ch(&my_thr, 0)  — 注册通道指针 (0=THR 油门)
 *   2. 串口收到字节后调用 ano_unprase() — 自动校验 + 按功能码分发
 */

#include "ano_send.h"
#include "ano_receive.h"
#include <string.h>

/* ---- 全局接收缓冲区 ---- */
Control_administer Control = {0};
GPS_RE_struct      gps_re  = {0};
float              imu_ref[7] = {0};
int16_t            imu_re[6]  = {0};
int16_t            vel_re[3]  = {0};

/* ---- 有效遥控帧计数 (仅校验通过的 0x40 帧递增, 供上层做链路判活) ---- */
static volatile uint32_t ctrl_frame_count = 0;

/* =========================================================================
 *  control_unprase  —  解析遥控数据帧 (功能码 = 0x40 / 0x41)
 *
 *  有效载荷布局 (从帧首 data[0] 算起, 每通道 2B int16 小端):
 *    data[ 6.. 7] = CH0  THR        油门
 *    data[ 8.. 9] = CH1  YAW        偏航/转角
 *    data[10..11] = CH2  SPEED_L    左轮速度
 *    data[12..13] = CH3  SPEED_R    右轮速度
 *    data[14..15] = CH4  STEER      舵机角度
 *    data[16..17] = CH5  VEL        速度
 *    data[18..19] = CH6  OMEGA      角速度
 *    data[20..21] = CH7  ODOM_X     里程计 X
 *    data[22..23] = CH8  ODOM_Y     里程计 Y
 *    data[24..25] = CH9  ODOM_THETA 里程计 θ
 *
 *  若对应通道指针为 NULL, 则跳过不写入.
 * ========================================================================= */

void control_unprase(unsigned char* data)
{
    // ch0: 油门
    if (Control.THR != NULL) *(Control.THR) = (int16_t)((data[7]  << 8) | data[6]);
    // ch1: 偏航/转角
    if (Control.YAW != NULL) *(Control.YAW) = (int16_t)((data[9]  << 8) | data[8]);

    // ch2: 左轮速度
    if (Control.SPEED_L != NULL) *(Control.SPEED_L) = (int16_t)((data[11] << 8) | data[10]);
    // ch3: 右轮速度
    if (Control.SPEED_R != NULL) *(Control.SPEED_R) = (int16_t)((data[13] << 8) | data[12]);
    // ch4: 舵机角度
    if (Control.STEER   != NULL) *(Control.STEER  ) = (int16_t)((data[15] << 8) | data[14]);

    // ch5: 速度
    if (Control.VEL   != NULL) *(Control.VEL  ) = (int16_t)((data[17] << 8) | data[16]);
    // ch6: 角速度
    if (Control.OMEGA != NULL) *(Control.OMEGA) = (int16_t)((data[19] << 8) | data[18]);

    // ch7: 里程计 X
    if (Control.ODOM_X     != NULL) *(Control.ODOM_X    ) = (int16_t)((data[21] << 8) | data[20]);
    // ch8: 里程计 Y
    if (Control.ODOM_Y     != NULL) *(Control.ODOM_Y    ) = (int16_t)((data[23] << 8) | data[22]);
    // ch9: 里程计 θ
    if (Control.ODOM_THETA != NULL) *(Control.ODOM_THETA) = (int16_t)((data[25] << 8) | data[24]);

    /* 走到这里说明帧头/地址/Fletcher-8 全部通过 -> 链路判活计数 */
    ctrl_frame_count++;
}

uint32_t ano_get_control_frames(void)
{
    return ctrl_frame_count;
}

/* =========================================================================
 *  imu_unprase  —  解析 IMU int16 帧 (12 字节 = 6 x int16, 小端)
 * ========================================================================= */

void imu_unprase(unsigned char* data)
{
    memcpy(imu_re, data + 6, sizeof(char) * 12);
}

/* =========================================================================
 *  imuf_unprase  —  解析 IMU float 帧 (28 字节 = 7 x float, 小端)
 * ========================================================================= */

void imuf_unprase(unsigned char* data)
{
    memcpy(imu_ref, data + 6, sizeof(char) * 28);
}

/* =========================================================================
 *  vel_unprase  —  解析速度帧 (6 字节 = 3 x int16, 小端)
 * ========================================================================= */

void vel_unprase(unsigned char* data)
{
    memcpy(vel_re, data + 6, sizeof(char) * 6);
}

/* =========================================================================
 *  gps_unprase  —  解析 GPS 定位帧
 *
 *  有效载荷布局:
 *    data[ 6]      = gps_sta        定位状态 (uint8)
 *    data[ 7]      = s_sum          卫星数   (uint8)
 *    data[ 8..11]  = lat  (int32)   纬度原始值 x 1e-7 -> 度
 *    data[12..15]  = lon  (int32)   经度原始值 x 1e-7 -> 度
 *    data[16..19]  = height (float) 海拔高度 (m)
 *    data[20..25]  = NED_vel[3]     NED 速度 (3 x int16, cm/s)
 *    data[26]      = PDOP           /2 后为单位值
 *    data[27]      = SACC           速度精度 /2
 *    data[28]      = VACC           垂直精度 /2
 * ========================================================================= */

void gps_unprase(unsigned char* data)
{
    gps_re.gps_sta = data[6];
    gps_re.s_sum   = data[7];

    int temp = 0;
    memcpy(&temp, data + 8,  sizeof(char) * 4);
    gps_re.lat = (double)temp / 10000000.0;
    memcpy(&temp, data + 12, sizeof(char) * 4);
    gps_re.lon = (double)temp / 10000000.0;

    memcpy(&gps_re.height, data + 16, sizeof(char) * 4);
    memcpy(gps_re.NED_vel, data + 20, sizeof(char) * 6);

    gps_re.PDOP = (float)data[26] / 2.0f;
    gps_re.SACC = (float)data[27] / 2.0f;
    gps_re.VACC = (float)data[28] / 2.0f;
}

/* =========================================================================
 *  ano_check  —  Fletcher-8 校验
 *
 *  返回: 1 = 校验通过, 0 = 校验失败 (帧头不匹配/地址不对/长度不足/校验错)
 * ========================================================================= */

uint8_t ano_check(unsigned char* data, int8_t length)
{
    /* 帧头 + 目标地址校验.
     * 上位机发送时复用 send_ANO_data(), DST 固定为 PC_ADDR(0x11).
     * 因此车载端检查 DST == PC_ADDR 来接收上位机指令帧,
     * 同时过滤本机自发自收的遥测帧 (遥测帧 DST 同样为 PC_ADDR).
     *
     * TODO: 上位机应区分指令/遥测的地址语义 (指令 DST=MY_ADDR), 届时此处改为 MY_ADDR. */
    if (data[0] != 0xAB || data[2] != MY_ADDR)
        return 0;

    uint16_t flen = (uint16_t)((data[5] << 8) | data[4]);
    if (length < (int8_t)(flen + 8))
        return 0;   /* 帧尚未收全 */

    uint8_t sumcheck = 0;
    uint8_t addcheck = 0;
    for (uint16_t i = 0; i < (flen + 6); i++) {
        sumcheck += data[i];
        addcheck += sumcheck;
    }

    if (sumcheck == data[flen + 6] && addcheck == data[flen + 7])
        return 1;   /* 校验通过 */
    else
        return 0;   /* 校验失败 */
}

/* =========================================================================
 *  ano_unprase  —  帧分发 (串口接收回调中调用)
 *
 *  先校验, 再按帧功能码 data[3] 分发到对应的解析函数.
 * ========================================================================= */

void ano_unprase(unsigned char* data, int8_t length)
{
    if (!ano_check(data, length))
        return;

    switch (data[3]) {
        case remote_control:  control_unprase(data); break;  /* 遥控数据 */
        case imu_send:        imu_unprase(data);     break;  /* IMU int16 */
        case speed:           vel_unprase(data);     break;  /* 速度 */
        case GPS_out:         gps_unprase(data);     break;  /* GPS 定位 */
        case imu_float:       imuf_unprase(data);    break;  /* IMU float */
        default: break;
    }
}

/* =========================================================================
 *  ano_set_control_ch  —  注册遥控通道指针
 *
 *  参数:
 *    data   — 指向 int16_t 变量的指针 (遥控数据更新时写入)
 *    ch_num — 通道号:
 *       0 = THR        油门
 *       1 = YAW        偏航/转角
 *       2 = SPEED_L    左轮速度
 *       3 = SPEED_R    右轮速度
 *       4 = STEER      舵机角度
 *       5 = VEL        速度
 *       6 = OMEGA      角速度
 *       7 = ODOM_X     里程计 X
 *       8 = ODOM_Y     里程计 Y
 *       9 = ODOM_THETA 里程计 θ
 *
 *  传 NULL 可注销对应通道.
 * ========================================================================= */

void ano_set_control_ch(int16_t* data, uint8_t ch_num)
{
    switch (ch_num) {
        case 0: Control.THR        = data; break;  /* 油门 */
        case 1: Control.YAW        = data; break;  /* 偏航/转角 */
        case 2: Control.SPEED_L    = data; break;  /* 左轮速度 */
        case 3: Control.SPEED_R    = data; break;  /* 右轮速度 */
        case 4: Control.STEER      = data; break;  /* 舵机角度 */
        case 5: Control.VEL        = data; break;  /* 速度 */
        case 6: Control.OMEGA      = data; break;  /* 角速度 */
        case 7: Control.ODOM_X     = data; break;  /* 里程计 X */
        case 8: Control.ODOM_Y     = data; break;  /* 里程计 Y */
        case 9: Control.ODOM_THETA = data; break;  /* 里程计 θ */
        default: break;
    }
}
