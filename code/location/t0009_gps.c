/**********************************************************************************************************************
 * \file t0009_gps.c
 * \brief Micoair T0009 (u-blox M9140) GPS 模块 / UBX 协议驱动实现
 *
 * UART_3 (TX P15_6 / RX P15_7), 115200 bps, 中断接收. 输出: UBX-NAV-PVT 位置速度时间.
 *
 * AURIX/TASKING 内存安全:
 *   - 所有 PVT 字段通过 memcpy 从 uint8_t 缓冲区偏移量读取
 *   - 不使用 #pragma pack 或结构体直接映射, 安全适配 TriCore 对齐要求
 *
 * \copyright BSD 3-Clause
 *********************************************************************************************************************/

#include "t0009_gps.h"
#include "zf_driver_uart.h"
#include "zf_driver_delay.h"
#include <string.h>

/* =========================================================================
 * 硬件引脚定义 (不修改固定, 参考 icm42688 中 SPI 引脚 #define 格式)
 * ========================================================================= */

#define T0009_UART      UART_3
#define T0009_TX_PIN    UART3_TX_P15_6
#define T0009_RX_PIN    UART3_RX_P15_7

/* =========================================================================
 * 1. 字节安全字段提取 (memcpy 防对齐崩溃)
 * ========================================================================= */

/** 从字节缓冲区偏移量读取 uint16_t (小端序) */
static inline uint16_t buf_get_u16le(const uint8_t* buf, uint32_t off)
{
    uint16_t val;
    memcpy(&val, buf + off, sizeof(val));
    return val;
}

/** 从字节缓冲区偏移量读取 uint32_t (小端序) */
static inline uint32_t buf_get_u32le(const uint8_t* buf, uint32_t off)
{
    uint32_t val;
    memcpy(&val, buf + off, sizeof(val));
    return val;
}

/** 从字节缓冲区偏移量读取 int32_t (小端序) */
static inline int32_t buf_get_i32le(const uint8_t* buf, uint32_t off)
{
    int32_t val;
    memcpy(&val, buf + off, sizeof(val));
    return val;
}

/* =========================================================================
 * 2. 底层串口操作
 * ========================================================================= */

/** 发送单个字节到 GPS UART */
static inline void uart_putc(uint8_t byte)
{
    uart_write_byte(T0009_UART, byte);
}

/** 从 GPS UART RX FIFO 读取一个字节 (非阻塞) */
static inline bool uart_getc(uint8_t* byte)
{
    return uart_query_byte(T0009_UART, byte);
}

/* =========================================================================
 * 3. UBX 帧封装与发送
 * ========================================================================= */

/**
 * @brief 计算 Fletcher-8 校验 (u-blox 规范)
 * @param data   数据起始指针
 * @param len    数据长度
 * @param ck_a   输出 CK_A
 * @param ck_b   输出 CK_B
 *
 * 算法: CK_A = sum(data[i]), CK_B = sum(CK_A_after_each_byte)
 * 校验范围: CLASS 字节到有效载荷最后一个字节 (不含同步头)
 */
void ublox_fletcher(const uint8_t* data, uint16_t len,
                           uint8_t* ck_a, uint8_t* ck_b)
{
    uint8_t a = 0, b = 0;
    for (uint16_t i = 0; i < len; i++) {
        a += data[i];
        b += a;
    }
    *ck_a = a;
    *ck_b = b;
}

/**
 * @brief 封装并发送一帧完整 UBX 消息
 * @param cls      消息类
 * @param id       消息 ID
 * @param payload  有效载荷 (可为 NULL, 若 len == 0)
 * @param len      有效载荷长度
 *
 * 帧格式: SYNC1 SYNC2 | CLASS ID | LEN_LO LEN_HI | PAYLOAD | CK_A CK_B
 * 校验范围: CLASS 到 PAYLOAD 末尾 (含 LEN 字段), 与 ublox 规范一致
 */
static void ublox_send_frame(uint8_t cls, uint8_t id,
                             const uint8_t* payload, uint16_t len)
{
    uint8_t ck_a, ck_b;
    uint8_t header[4];
    uint16_t i;

    /* 同步头 (不参与校验) */
    uart_putc(UBX_SYNC1);
    uart_putc(UBX_SYNC2);

    /* 类 + ID + 长度 (小端序), 参与校验 */
    header[0] = cls;
    header[1] = id;
    header[2] = (uint8_t)(len & 0xFF);
    header[3] = (uint8_t)((len >> 8) & 0xFF);

    uart_putc(header[0]);
    uart_putc(header[1]);
    uart_putc(header[2]);
    uart_putc(header[3]);

    /* 初始化 Fletcher 校验: CK_A = CLASS, CK_B = CLASS */
    ck_a = header[0];
    ck_b = header[0];
    ck_a += header[1]; ck_b += ck_a;
    ck_a += header[2]; ck_b += ck_a;
    ck_a += header[3]; ck_b += ck_a;

    /* 有效载荷 + 更新校验 */
    for (i = 0; i < len; i++) {
        uart_putc(payload[i]);
        ck_a += payload[i];
        ck_b += ck_a;
    }

    /* 校验和 */
    uart_putc(ck_a);
    uart_putc(ck_b);
}

/* =========================================================================
 * 4. UBX 配置消息
 *
 * 以下有效载荷布局参考 ublox 规范的 data[] 字段偏移量,
 * 确保与 u-blox M9 协议规范完全一致.
 * ========================================================================= */

/**
 * @brief UBX-CFG-PRT: 配置 UART 串口参数
 *
 * 帧结构: B5 62 | 06 00 | 14 00 | 20B payload | CK_A CK_B
 *
 * 有效载荷布局 (20 字节, 参考 ublox_cfg_port):
 *   [0]    = portID (1 = UART1)
 *   [1]    = reserved1
 *   [2..3] = txReady pin config (0 = 不使用)
 *   [4..7] = UART mode (0x000008D0 = 8N1)
 *   [8..11]= baudRate (LE)
 *   [12..13]= inProtoMask (0x07 = UBX + NMEA + RTCM)
 *   [14..15]= outProtoMask (0x01 = UBX only)
 *   [16..17]= flags
 *   [18..19]= reserved5
 */
static void ublox_cfg_prt(uint32_t baudrate)
{
    uint8_t p[20];
    memset(p, 0, sizeof(p));

    p[0]  = 0x01;                                    /* portID = UART1 */
    p[1]  = 0x00;                                    /* reserved1 */
    p[2]  = 0x00; p[3]  = 0x00;                     /* txReady = 0 */
    p[4]  = 0xD0; p[5]  = 0x08;                     /* mode = 8N1 (0x08D0 LE) */
    p[6]  = 0x00; p[7]  = 0x00;                     /* mode 高位 (0) */
    p[8]  = (uint8_t)(baudrate & 0xFF);              /* baudRate LE */
    p[9]  = (uint8_t)((baudrate >> 8) & 0xFF);
    p[10] = (uint8_t)((baudrate >> 16) & 0xFF);
    p[11] = (uint8_t)((baudrate >> 24) & 0xFF);
    p[12] = 0x07; p[13] = 0x00;                     /* inProtoMask = UBX+NMEA+RTCM */
    p[14] = 0x01; p[15] = 0x00;                     /* outProtoMask = UBX only */
    p[16] = 0x00; p[17] = 0x00;                     /* flags */
    p[18] = 0x00; p[19] = 0x00;                     /* reserved5 */

    ublox_send_frame(UBX_CLASS_CFG, UBX_CFG_PRT, p, sizeof(p));
}

/**
 * @brief UBX-CFG-RATE: 设置测量与导航更新率
 *
 * 帧结构: B5 62 | 06 08 | 06 00 | 6B payload | CK_A CK_B
 *
 * 有效载荷布局 (6 字节, 参考 ublox_cfg_rate):
 *   [0..1] = measRate [ms] (LE)
 *   [2..3] = navRate (1 = 每次测量输出)
 *   [4..5] = timeRef (0 = UTC, 1 = GPS time)
 *
 * 注意: M9140 在 >=10Hz 时内部导航会被限制为 16 Hz (M9 为 32 Hz).
 *       为确保稳定建议测量间隔为 8Hz (125ms).
 */
static void ublox_cfg_rate(uint16_t meas_rate_ms)
{
    uint8_t p[6];
    memset(p, 0, sizeof(p));

    p[0] = (uint8_t)(meas_rate_ms & 0xFF);           /* measRate [ms] LE */
    p[1] = (uint8_t)((meas_rate_ms >> 8) & 0xFF);
    p[2] = 0x01; p[3] = 0x00;                         /* navRate = 1 */
    p[4] = 0x01; p[5] = 0x00;                         /* timeRef = GPS time */

    ublox_send_frame(UBX_CLASS_CFG, UBX_CFG_RATE, p, sizeof(p));
}

/**
 * @brief UBX-CFG-NAV5: 设置导航引擎参数
 *
 * 帧结构: B5 62 | 06 24 | 24 00 | 36B payload | CK_A CK_B
 *
 * 有效载荷布局 (36 字节, 参考 ublox_cfg_nav5):
 *   [0..1]  = mask (0xFFFF = 全部参数有效)
 *   [2]     = dynModel (动态平台模型)
 *   [3]     = fixMode (定位模式, 3 = 自动 2D/3D)
 *   [4..7]  = fixedAlt [cm] (仅 2D 模式使用, 此处为 0)
 *   [8..11] = fixedAltVar [cm^2] (10000 = sigma = 1m)
 *   [12]    = minElev [deg] (最小仰角)
 *   [13]    = drLimit (0 = 禁用)
 *   [14..15]= pDOP (250 = 25.0)
 *   [16..17]= tDOP (250 = 25.0)
 *   [18..19]= pAcc (100)
 *   [20..21]= tAcc (350)
 *   [22]    = staticHoldThresh [cm/s] (0 = 关闭)
 *   [23]    = dgnssTimeout [s] (60)
 *   [24]    = cnoThreshNumSVs (0)
 *   [25]    = cnoThresh [dBHz] (25)
 *   [26..35]= reserved (全 0)
 */
static void ublox_cfg_nav5(const t0009_config_t* cfg)
{
    uint8_t p[36];
    memset(p, 0, sizeof(p));

    p[0]  = 0xFF; p[1]  = 0xFF;                       /* mask: 全部应用 */
    p[2]  = (uint8_t)cfg->dyn_model;                   /* 动态平台模型 */
    p[3]  = cfg->fix_mode;                             /* 定位模式 (3=自动2D/3D) */
    /* fixedAlt = 0 (仅2D模式使用, 3D模式此值被忽略) */
    p[4]  = 0x00; p[5]  = 0x00; p[6]  = 0x00; p[7]  = 0x00;
    /* fixedAltVar = 10000 cm^2 (sigma = 1m) */
    p[8]  = 0x10; p[9]  = 0x27; p[10] = 0x00; p[11] = 0x00;
    p[12] = cfg->min_elev_deg;                         /* 最小仰角 */
    p[13] = 0x00;                                       /* drLimit (禁用) */
    p[14] = 0xFA; p[15] = 0x00;                        /* pDOP = 250 (25.0) */
    p[16] = 0xFA; p[17] = 0x00;                        /* tDOP = 250 (25.0) */
    p[18] = 0x64; p[19] = 0x00;                        /* pAcc = 100 */
    p[20] = 0x5E; p[21] = 0x01;                        /* tAcc = 350 */
    p[22] = 0x00;                                       /* staticHoldThresh [cm/s] */
    p[23] = 60;                                         /* dgnssTimeout [s] */
    p[24] = 0x00;                                       /* cnoThreshNumSVs */
    p[25] = cfg->cno_thresh_dbhz;                      /* C/N0 阈值 [dBHz] */
    /* reserved: 10 字节 (全 0, 由 memset 保证) */
    /* p[26..35] = 0 */

    ublox_send_frame(UBX_CLASS_CFG, UBX_CFG_NAV5, p, sizeof(p));
}

/**
 * @brief UBX-CFG-MSG: 使能/禁止指定消息输出
 * @param msg_class  目标消息类
 * @param msg_id     目标消息 ID
 * @param rate       输出率 (0=禁止, 1=每次测量输出)
 *
 * 有效载荷布局 (3 字节):
 *   [0] = msgClass
 *   [1] = msgID
 *   [2] = rate
 */
static void ublox_cfg_msg(uint8_t msg_class, uint8_t msg_id, uint8_t rate)
{
    uint8_t p[3];
    p[0] = msg_class;
    p[1] = msg_id;
    p[2] = rate;
    ublox_send_frame(UBX_CLASS_CFG, UBX_CFG_MSG, p, sizeof(p));
}

/* =========================================================================
 * 5. 有效载荷解析 (内存安全)
 * ========================================================================= */

/**
 * @brief 从原始字节缓冲区解析 UBX-NAV-PVT 有效载荷
 *
 * 安全使用 memcpy + 固定偏移量提取字段, 不使用结构体映射.
 * 这是为 AURIX/TASKING 平台不支持 #pragma pack(1) 而设计的方案.
 *
 * 单位转换 (参考 ublox_payload_decode):
 *   lat/lon: 1e-7 deg → deg
 *   hMSL:    mm → m
 *   velN/E/D: mm/s → m/s
 *   gSpeed:  mm/s → m/s
 *   heading: 1e-5 deg → deg
 *   hAcc/vAcc: mm → m
 *   sAcc:    mm/s → m/s
 *   cAcc:    1e-5 deg → deg
 */
static void ublox_decode_pvt(t0009_t* dev)
{
    const uint8_t* buf = dev->payload_buf;

    /* ---- 只处理 NAV-PVT ---- */
    if (dev->msg_class != UBX_CLASS_NAV || dev->msg_id != UBX_NAV_PVT)
        return;

    /* ---- 原始值提取 (固定偏移 + memcpy, 内存安全) ---- */
    uint32_t iTOW    = buf_get_u32le(buf, UBX_PVT_OFF_ITOW);
    int32_t  lon_raw = buf_get_i32le(buf, UBX_PVT_OFF_LON);
    int32_t  lat_raw = buf_get_i32le(buf, UBX_PVT_OFF_LAT);
    int32_t  hMSL    = buf_get_i32le(buf, UBX_PVT_OFF_HMSL);
    uint32_t hAcc    = buf_get_u32le(buf, UBX_PVT_OFF_HACC);
    uint32_t vAcc    = buf_get_u32le(buf, UBX_PVT_OFF_VACC);
    int32_t  velN    = buf_get_i32le(buf, UBX_PVT_OFF_VELN);
    int32_t  velE    = buf_get_i32le(buf, UBX_PVT_OFF_VELE);
    int32_t  velD    = buf_get_i32le(buf, UBX_PVT_OFF_VELD);
    int32_t  gSpeed  = buf_get_i32le(buf, UBX_PVT_OFF_GSPEED);
    int32_t  heading = buf_get_i32le(buf, UBX_PVT_OFF_HEADING);
    uint32_t sAcc    = buf_get_u32le(buf, UBX_PVT_OFF_SACC);
    uint32_t cAcc    = buf_get_u32le(buf, UBX_PVT_OFF_CACC);

    /* ---- 单字节字段直接读取 (uint8_t 自然对齐) ---- */
    uint8_t  fixType = buf[UBX_PVT_OFF_FIX_TYPE];
    uint8_t  numSV   = buf[UBX_PVT_OFF_NUM_SV];
    uint16_t year    = buf_get_u16le(buf, UBX_PVT_OFF_YEAR);
    uint8_t  month   = buf[UBX_PVT_OFF_MONTH];
    uint8_t  day     = buf[UBX_PVT_OFF_DAY];
    uint8_t  hour    = buf[UBX_PVT_OFF_HOUR];
    uint8_t  min     = buf[UBX_PVT_OFF_MIN];
    uint8_t  sec     = buf[UBX_PVT_OFF_SEC];

    /* ---- 单位转换: 原始值 → SI (参考 ublox_payload_decode) ---- */
    dev->data.time      = (float)iTOW / 1000.0f;          /* ms → s */
    dev->data.latitude  = (double)lat_raw * 1e-7;         /* 1e-7 deg → deg */
    dev->data.longitude = (double)lon_raw * 1e-7;
    dev->data.altitude  = (float)hMSL * 0.001f;           /* mm → m */
    dev->data.h_acc     = (float)hAcc * 0.001f;           /* mm → m */
    dev->data.v_acc     = (float)vAcc * 0.001f;
    dev->data.vel_n     = (float)velN * 0.001f;           /* mm/s → m/s */
    dev->data.vel_e     = (float)velE * 0.001f;
    dev->data.vel_d     = (float)velD * 0.001f;
    dev->data.speed     = (float)gSpeed * 0.001f;
    dev->data.heading   = (float)heading * 1e-5f;         /* 1e-5 deg → deg */
    dev->data.s_acc     = (float)sAcc * 0.001f;
    dev->data.c_acc     = (float)cAcc * 1e-5f;
    dev->data.fix_type  = fixType;
    dev->data.num_sv    = numSV;

    /* ---- UTC 时间 ---- */
    dev->utc_time.year  = year;
    dev->utc_time.month = month;
    dev->utc_time.day   = day;
    dev->utc_time.hour  = hour;
    dev->utc_time.min   = min;
    dev->utc_time.sec   = sec;

    dev->new_data = true;
}

/* =========================================================================
 * 6. UBX 帧解析状态机 (每个字节调用一次, 通过 UART ISR)
 *
 * 状态转换详情参考 ublox_parse_char.
 * 不同之处: 有效载荷存入 uint8_t 缓冲区而非直接映射到结构体,
 *         这是因 TriCore 平台 #pragma pack(1) 不可靠.
 * ========================================================================= */

static void ublox_parse_byte(t0009_t* dev, uint8_t byte)
{
    switch (dev->parse_state) {

    /* ---- 等待同步字节 1 (0xB5) ---- */
    case T0009_PARSE_SYNC1:
        if (byte == UBX_SYNC1)
            dev->parse_state = T0009_PARSE_SYNC2;
        break;

    /* ---- 等待同步字节 2 (0x62) ---- */
    case T0009_PARSE_SYNC2:
        dev->parse_state = (byte == UBX_SYNC2)
                         ? T0009_PARSE_CLASS
                         : T0009_PARSE_SYNC1;
        break;

    /* ---- 消息类 (CK_A, CK_B 从 CLASS 字节开始更新, 参考实现值有效) ---- */
    case T0009_PARSE_CLASS:
        dev->msg_class       = byte;
        dev->rx_ck_a         = byte;       /* CK_A = CLASS */
        dev->rx_ck_b         = byte;       /* CK_B = CLASS (后续 CK_A+=data; CK_B+=CK_A) */
        dev->parse_state     = T0009_PARSE_ID;
        break;

    /* ---- 消息 ID ---- */
    case T0009_PARSE_ID:
        dev->msg_id          = byte;
        dev->rx_ck_a        += byte;
        dev->rx_ck_b        += dev->rx_ck_a;
        dev->parse_state     = T0009_PARSE_LEN1;
        break;

    /* ---- 长度低字节 ---- */
    case T0009_PARSE_LEN1:
        dev->payload_len     = byte;
        dev->rx_ck_a        += byte;
        dev->rx_ck_b        += dev->rx_ck_a;
        dev->parse_state     = T0009_PARSE_LEN2;
        break;

    /* ---- 长度高字节 ---- */
    case T0009_PARSE_LEN2:
        dev->payload_len    |= (uint16_t)byte << 8;
        dev->rx_ck_a        += byte;
        dev->rx_ck_b        += dev->rx_ck_a;

        /* 大小约束 (与 ublox 实现一致: >= UBLOX_MAX_PAYLOAD-1 则丢弃) */
        if (dev->payload_len >= (UBX_MAX_PAYLOAD - 1)) {
            dev->payload_len = 0;
            dev->parse_state = T0009_PARSE_SYNC1;
        } else if (dev->payload_len > 0) {
            dev->parse_count = 0;
            dev->parse_state = T0009_PARSE_PAYLOAD;
        } else {
            /* 零长度有效载荷, 直接进入校验 */
            dev->parse_state = T0009_PARSE_CKA;
        }
        break;

    /* ---- 有效载荷 (存入字节缓冲区, 不使用结构体映射) ---- */
    case T0009_PARSE_PAYLOAD:
        dev->payload_buf[dev->parse_count++] = byte;
        dev->rx_ck_a        += byte;
        dev->rx_ck_b        += dev->rx_ck_a;
        if (dev->parse_count >= dev->payload_len)
            dev->parse_state = T0009_PARSE_CKA;
        break;

    /* ---- 校验 CK_A ---- */
    case T0009_PARSE_CKA:
        if (byte == dev->rx_ck_a) {
            dev->parse_state = T0009_PARSE_CKB;
        } else {
            dev->parse_state  = T0009_PARSE_SYNC1;
            dev->checksum_errors++;
        }
        break;

    /* ---- 校验 CK_B ---- */
    case T0009_PARSE_CKB:
        dev->parse_state = T0009_PARSE_SYNC1;
        if (byte == dev->rx_ck_b) {
            /* 帧校验通过, 解码有效载荷 */
            ublox_decode_pvt(dev);
        } else {
            dev->checksum_errors++;
        }
        break;

    /* ---- 异常状态恢复 ---- */
    default:
        dev->parse_state = T0009_PARSE_SYNC1;
        break;
    }
}

/* =========================================================================
 * 7. 默认配置 (参考 icm42688 kDefaultConfig)
 * ========================================================================= */

static const t0009_config_t kDefaultConfig = {
    .baudrate        = 115200,
    .meas_rate_ms    = 125,
    .dyn_model       = T0009_DYN_AUTOMOTIVE,
    .fix_mode        = 3,        /* 自动 2D/3D */
    .min_elev_deg    = 10,       /* 最小仰角 10 deg */
    .cno_thresh_dbhz = 25,       /* C/N0 阈值 25 dBHz */
};

/* =========================================================================
 * 8. 公开 API 实现
 * ========================================================================= */

/**
 * @brief 初始化 GPS 模块
 *
 * 执行顺序 (参考 ublox_init):
 *   1. 系统延迟 300ms (模块启动)
 *   2. UART 硬件初始化
 *   3. 串口配置 (UBX-CFG-PRT)
 *   4. 测量速率配置 (UBX-CFG-RATE)
 *   5. 导航引擎配置 (UBX-CFG-NAV5)
 *   6. 使能 NAV-PVT 消息 (UBX-CFG-MSG, rate=1)
 *   7. 开启 UART 接收中断
 */
bool t0009_init(t0009_t* dev, const t0009_config_t* config)
{
    if (!dev) return false;

    /* ---- 配置参数 (NULL 使用默认值) ---- */
    if (config) dev->config = *config;
    else        dev->config = kDefaultConfig;

    /* ---- 清零数据结构与解析状态 ---- */
    memset(&dev->data,      0, sizeof(dev->data));
    memset(&dev->utc_time,  0, sizeof(dev->utc_time));
    memset(dev->payload_buf, 0, sizeof(dev->payload_buf));
    dev->parse_state     = T0009_PARSE_SYNC1;
    dev->parse_count     = 0;
    dev->payload_len     = 0;
    dev->msg_class       = 0;
    dev->msg_id          = 0;
    dev->rx_ck_a         = 0;
    dev->rx_ck_b         = 0;
    dev->checksum_errors = 0;
    dev->new_data        = false;

    /* ---- 1. 系统延迟 (模块启动时间约 300ms) ---- */
    system_delay_ms(300);

    /* ---- 2. UART 硬件初始化 ---- */
    uart_init(T0009_UART, dev->config.baudrate, T0009_TX_PIN, T0009_RX_PIN);

    /* ---- 3. UART 串口配置 (UBX-CFG-PRT) ---- */
    ublox_cfg_prt(dev->config.baudrate);
    system_delay_ms(5);

    /* ---- 4. 测量速率 (UBX-CFG-RATE) ---- */
    ublox_cfg_rate(dev->config.meas_rate_ms);
    system_delay_ms(5);

    /* ---- 5. 导航引擎 (UBX-CFG-NAV5) ---- */
    ublox_cfg_nav5(&dev->config);
    system_delay_ms(5);

    /* ---- 6. 使能 NAV-PVT 消息 (UBX-CFG-MSG, rate=1 每次输出) ---- */
    ublox_cfg_msg(UBX_CLASS_NAV, UBX_NAV_PVT, 1);
    system_delay_ms(5);

    /* ---- 7. 开启 UART 接收中断 ---- */
    uart_rx_interrupt(T0009_UART, 1);

    return true;
}

bool t0009_data_ready(t0009_t* dev)
{
    if (!dev) return false;
    bool ready = dev->new_data;
    dev->new_data = false;
    return ready;
}

bool t0009_get_pvt(const t0009_t* dev, GPS_DATA_t* pvt)
{
    if (!dev || !pvt) return false;
    *pvt = dev->data;
    return true;
}

void t0009_get_utc_time(const t0009_t* dev, UTC_TIME_t* t)
{
    if (dev && t) *t = dev->utc_time;
}

uint16_t t0009_checksum_errors(const t0009_t* dev)
{
    if (!dev) return 0;
    return dev->checksum_errors;
}

void t0009_uart_isr(t0009_t* dev)
{
    uint8_t byte;
    if (!dev) return;

    /* 读取 UART FIFO 中所有可用字节直到清空 */
    while (uart_getc(&byte)) {
        ublox_parse_byte(dev, byte);
    }
}
