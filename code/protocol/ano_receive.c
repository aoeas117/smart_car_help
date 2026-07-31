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

/* 从帧内偏移 off 取一个小端 int16 (off 以帧首 data[0] 为基准) */
static inline int16_t rd_i16(const unsigned char* data, uint16_t off)
{
    return (int16_t)((uint16_t)((uint16_t)data[off + 1] << 8) | (uint16_t)data[off]);
}

void control_unprase(unsigned char* data, uint16_t payload_len)
{
    /* 按 *实际载荷长度* 逐通道写入。
     *
     * 原来无条件读 data[6..25] (10 通道), 而 ano_check() 只保证收满 flen+8 字节。
     * 上位机发一个 flen 较小的 0x40 帧 (哪怕 flen=0 也能凑出合法校验), 就会把
     * 缓冲区里上一帧的残留字节当成油门/转角写进 rc_throttle/rc_steer ——
     * 而且随后还 ctrl_frame_count++, 把失控保护的链路判活一起骗过去。
     * 缓冲区是 256 字节, 读不出边界, 所以症状不是崩溃而是"指令莫名跳变"。
     *
     * 现在缺的通道保持原值不动: 上位机只发 2 通道 (4 字节) 也是合法的短帧。 */
    #define CH_OK(n)  (payload_len >= (uint16_t)((n) + 1) * 2u)

    // ch0: 油门
    if (CH_OK(0) && Control.THR != NULL) *(Control.THR) = rd_i16(data, 6);
    // ch1: 偏航/转角
    if (CH_OK(1) && Control.YAW != NULL) *(Control.YAW) = rd_i16(data, 8);

    // ch2: 左轮速度
    if (CH_OK(2) && Control.SPEED_L != NULL) *(Control.SPEED_L) = rd_i16(data, 10);
    // ch3: 右轮速度
    if (CH_OK(3) && Control.SPEED_R != NULL) *(Control.SPEED_R) = rd_i16(data, 12);
    // ch4: 舵机角度
    if (CH_OK(4) && Control.STEER   != NULL) *(Control.STEER  ) = rd_i16(data, 14);

    // ch5: 速度
    if (CH_OK(5) && Control.VEL   != NULL) *(Control.VEL  ) = rd_i16(data, 16);
    // ch6: 角速度
    if (CH_OK(6) && Control.OMEGA != NULL) *(Control.OMEGA) = rd_i16(data, 18);

    // ch7: 里程计 X
    if (CH_OK(7) && Control.ODOM_X     != NULL) *(Control.ODOM_X    ) = rd_i16(data, 20);
    // ch8: 里程计 Y
    if (CH_OK(8) && Control.ODOM_Y     != NULL) *(Control.ODOM_Y    ) = rd_i16(data, 22);
    // ch9: 里程计 θ
    if (CH_OK(9) && Control.ODOM_THETA != NULL) *(Control.ODOM_THETA) = rd_i16(data, 24);

    #undef CH_OK

    /* 走到这里说明帧头/地址/Fletcher-8 全部通过 -> 链路判活计数。
     * 只有真正带了油门通道的帧才算有效遥控帧 —— 否则一个 flen=0 的空帧
     * 就能把失控保护一直续命, 那正是失控保护要防的情况。 */
    if (payload_len >= 2u) {
        ctrl_frame_count++;
    }
}

uint32_t ano_get_control_frames(void)
{
    return ctrl_frame_count;
}

/* =========================================================================
 *  imu_unprase  —  解析 IMU int16 帧 (12 字节 = 6 x int16, 小端)
 * ========================================================================= */

void imu_unprase(unsigned char* data, uint16_t payload_len)
{
    if (payload_len < 12u) return;      /* 短帧不解析, 见 control_unprase 的说明 */
    memcpy(imu_re, data + 6, 12);
}

/* =========================================================================
 *  imuf_unprase  —  解析 IMU float 帧 (28 字节 = 7 x float, 小端)
 * ========================================================================= */

void imuf_unprase(unsigned char* data, uint16_t payload_len)
{
    if (payload_len < 28u) return;
    memcpy(imu_ref, data + 6, 28);
}

/* =========================================================================
 *  vel_unprase  —  解析速度帧 (6 字节 = 3 x int16, 小端)
 * ========================================================================= */

void vel_unprase(unsigned char* data, uint16_t payload_len)
{
    if (payload_len < 6u) return;
    memcpy(vel_re, data + 6, 6);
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

void gps_unprase(unsigned char* data, uint16_t payload_len)
{
    if (payload_len < 23u) return;      /* data[6..28] = 23 字节载荷 */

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

uint8_t ano_check(unsigned char* data, uint16_t length, uint16_t* payload_len)
{
    uint16_t flen;
    uint8_t  sumcheck = 0;
    uint8_t  addcheck = 0;
    uint16_t i;

    if (payload_len) *payload_len = 0;

    /* 至少要有 8 字节 (帧头 6 + 校验 2) 才谈得上解析 */
    if (length < 8u)
        return 0;

    /* 帧头 + 目标地址校验.
     *
     * 上下行按 *目标地址* 区分, 不是按功能码:
     *   下行 (上位机→车)  D_ADDR = MY_ADDR (0xFD)  → 本函数接收
     *   上行 (车→上位机)  D_ADDR = PC_ADDR (0x11)  → 本函数拒绝
     * 这样无线透传模块回显 / TX-RX 接反 / 地面站转发导致的自发自收, 会因为
     * 地址不符而被丢掉, 不会把车辆自己的遥测帧当成遥控指令执行。 */
    if (data[0] != 0xAB || data[2] != MY_ADDR)
        return 0;

    flen = (uint16_t)(((uint16_t)data[5] << 8) | (uint16_t)data[4]);

    /* length 与 flen 一律用 uint16 比较。
     * 原来是 `int8_t length` 且判据写成 length < (int8_t)(flen + 8):
     *   - flen >= 120 时 (int8_t)(flen+8) 溢出成负数, 判据失效
     *   - 调用方传进来的长度先被截成 int8_t, >=128 的帧变负数直接被拒
     * 净效果是 >=128 字节的帧永远收不进来 (失败方向是安全的, 但功能是坏的)。 */
    if ((uint32_t)flen + 8u > (uint32_t)length)
        return 0;   /* 帧尚未收全 */

    for (i = 0; i < (uint16_t)(flen + 6u); i++) {
        sumcheck += data[i];
        addcheck += sumcheck;
    }

    if (sumcheck == data[flen + 6] && addcheck == data[flen + 7]) {
        if (payload_len) *payload_len = flen;
        return 1;   /* 校验通过 */
    }
    return 0;       /* 校验失败 */
}

/* =========================================================================
 *  ano_unprase  —  帧分发 (串口接收回调中调用)
 *
 *  先校验, 再按帧功能码 data[3] 分发到对应的解析函数.
 * ========================================================================= */

void ano_unprase(unsigned char* data, uint16_t length)
{
    uint16_t payload_len = 0;

    if (!ano_check(data, length, &payload_len))
        return;

    /* payload_len 一路传下去: 每个解析函数自己检查够不够它要的字节数。
     * 校验通过只说明"这帧是完整且没被改坏的", 不说明"它带了那么多通道"。 */
    switch (data[3]) {
        case remote_control:
        case ctrl_aux:        control_unprase(data, payload_len); break;  /* 遥控数据 */
        case imu_send:        imu_unprase(data, payload_len);     break;  /* IMU int16 */
        case speed:           vel_unprase(data, payload_len);     break;  /* 速度 */
        case GPS_out:         gps_unprase(data, payload_len);     break;  /* GPS 定位 */
        case imu_float:       imuf_unprase(data, payload_len);    break;  /* IMU float */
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
