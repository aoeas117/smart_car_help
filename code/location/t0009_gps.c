/**********************************************************************************************************************
 * \file t0009_gps.c
 * \brief Micoair T0009 (u-blox M9140) GPS ģ�� �� UBX Э������ʵ��
 *
 * UART_3 (TX P15_6 / RX P15_7), 115200 bps, �жϽ���. ���: UBX-NAV-PVT ����������.
 *

 * AURIX/TASKING ���밲ȫ:
 *   - ���� PVT �ֶ�ͨ�� memcpy �� uint8_t ��������ƫ������ȡ
 *   - ��ʹ�� #pragma pack ��ṹ��ֱ��ӳ��, ��ȫ���� TriCore ��������
 *
 * \copyright BSD 3-Clause
 *********************************************************************************************************************/

#include "t0009_gps.h"
#include "zf_driver_uart.h"
#include "zf_driver_delay.h"
#include <string.h>

/* =========================================================================
 * Ӳ�����Ŷ��� (�����ڹ̶�, �ο� icm42688 �� SPI ���� #define ��ʽ)
 * ========================================================================= */

#define T0009_UART      UART_3
#define T0009_TX_PIN    UART3_TX_P15_6
#define T0009_RX_PIN    UART3_RX_P15_7

/* =========================================================================
 * 1. �ֽ���ȫ��������ȡ (memcpy �����������)
 * ========================================================================= */

/** ���ֽڻ�������ƫ������ȡ uint16_t (С����) */
static inline uint16_t buf_get_u16le(const uint8_t* buf, uint32_t off)
{
    uint16_t val;
    memcpy(&val, buf + off, sizeof(val));
    return val;
}

/** ���ֽڻ�������ƫ������ȡ uint32_t (С����) */
static inline uint32_t buf_get_u32le(const uint8_t* buf, uint32_t off)
{
    uint32_t val;
    memcpy(&val, buf + off, sizeof(val));
    return val;
}

/** ���ֽڻ�������ƫ������ȡ int32_t (С����) */
static inline int32_t buf_get_i32le(const uint8_t* buf, uint32_t off)
{
    int32_t val;
    memcpy(&val, buf + off, sizeof(val));
    return val;
}

/* =========================================================================
 * 2. �ײ㴮�ڲ���
 * ========================================================================= */

/** ���͵����ֽڵ� GPS UART */
static inline void uart_putc(uint8_t byte)
{
    uart_write_byte(T0009_UART, byte);
}

/** �� GPS UART ���� FIFO ��ȡһ���ֽ� (������) */
static inline bool uart_getc(uint8_t* byte)
{
    return uart_query_byte(T0009_UART, byte);
}

/* =========================================================================
 * 3. UBX ֡��װ�뷢��
 * ========================================================================= */

/**
 * @brief ���� Fletcher-8 У��� (u-blox �淶)
 * @param data   ������ʼָ��
 * @param len    ���ݳ���
 * @param ck_a   ��� CK_A
 * @param ck_b   ��� CK_B
 *
 * �㷨: CK_A = sum(data[i]), CK_B = sum(CK_A_after_each_byte)
 * У�鷶Χ: CLASS �ֽڵ���Ч�غ����һ�ֽ� (����ͬ����)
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
 * @brief ��װ������һ֡������ UBX ��Ϣ
 * @param cls      ��Ϣ���
 * @param id       ��Ϣ ID
 * @param payload  ��Ч�غ� (��Ϊ NULL, �� len == 0)
 * @param len      ��Ч�غɳ���
 *
 * ֡��ʽ: SYNC1 SYNC2 | CLASS ID | LEN_LO LEN_HI | PAYLOAD | CK_A CK_B
 * У�鷶Χ: CLASS �� PAYLOAD ĩβ (�� LEN �ֶ�), �� ublox.c.tmp һ��
 */
static void ublox_send_frame(uint8_t cls, uint8_t id,
                             const uint8_t* payload, uint16_t len)
{
    uint8_t ck_a, ck_b;
    uint8_t header[4];
    uint16_t i;

    /* ͬ���� (������У��) */
    uart_putc(UBX_SYNC1);
    uart_putc(UBX_SYNC2);

    /* �� + ID + ���� (С����), ����У�� */
    header[0] = cls;
    header[1] = id;
    header[2] = (uint8_t)(len & 0xFF);
    header[3] = (uint8_t)((len >> 8) & 0xFF);

    uart_putc(header[0]);
    uart_putc(header[1]);
    uart_putc(header[2]);
    uart_putc(header[3]);

    /* ��ʼ�� Fletcher У��: CK_A = CLASS, CK_B = CLASS */
    ck_a = header[0];
    ck_b = header[0];
    ck_a += header[1]; ck_b += ck_a;
    ck_a += header[2]; ck_b += ck_a;
    ck_a += header[3]; ck_b += ck_a;

    /* ��Ч�غ� + �ۼ�У�� */
    for (i = 0; i < len; i++) {
        uart_putc(payload[i]);
        ck_a += payload[i];
        ck_b += ck_a;
    }

    /* У��� */
    uart_putc(ck_a);
    uart_putc(ck_b);
}

/* =========================================================================
 * 4. UBX ��������
 *
 * ���º�������Ч�غɲ����ϸ���� ubox.c.tmp �е� data[] ����ƫ����,
 * ȷ���� u-blox M9 Э��淶��ȫһ��.
 * ========================================================================= */

/**
 * @brief UBX-CFG-PRT: ���� UART �˿ڲ���
 *
 * ֡�ṹ: B5 62 | 06 00 | 14 00 | 20B payload | CK_A CK_B
 *
 * ��Ч�غɲ��� (20 �ֽ�, ���� ubox.c.tmp ublox_cfg_port):
 *   [0]    = portID (1 = UART1)
 *   [1]    = reserved1
 *   [2..3] = txReady pin config (0 = ��ʹ��)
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
    p[6]  = 0x00; p[7]  = 0x00;                     /* mode ���� (0) */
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
 * @brief UBX-CFG-RATE: ���ò����뵼����������
 *
 * ֡�ṹ: B5 62 | 06 08 | 06 00 | 6B payload | CK_A CK_B
 *
 * ��Ч�غɲ��� (6 �ֽ�, ���� ubox.c.tmp ublox_cfg_rate):
 *   [0..1] = measRate [ms] (LE)
 *   [2..3] = navRate (1 = ÿ�β��������)
 *   [4..5] = timeRef (0 = UTC, 1 = GPS time)
 *
 * ע��: M9140 �� >=10Hz ʱ�����������ᱻ����Ϊ 16 �� (M9 Ϊ 32 ��).
 *       ����ȫ�����ǣ�����������ʲ����� 8Hz (125ms).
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
 * @brief UBX-CFG-NAV5: ���õ����������
 *
 * ֡�ṹ: B5 62 | 06 24 | 24 00 | 36B payload | CK_A CK_B
 *
 * ��Ч�غɲ��� (36 �ֽ�, ���� ubox.c.tmp ublox_cfg_nav5):
 *   [0..1]  = mask (0xFFFF = ȫ��������Ч)
 *   [2]     = dynModel (��̬ƽ̨ģ��)
 *   [3]     = fixMode (��λģʽ, 3 = �Զ� 2D/3D)
 *   [4..7]  = fixedAlt [cm] (�� 2D ģʽʹ��, ��Ϊ 0)
 *   [8..11] = fixedAltVar [cm^2] (10000 �� sigma = 1m)
 *   [12]    = minElev [deg] (�����������)
 *   [13]    = drLimit (0 = ������)
 *   [14..15]= pDOP (250 �� 25.0)
 *   [16..17]= tDOP (250 �� 25.0)
 *   [18..19]= pAcc (100)
 *   [20..21]= tAcc (350)
 *   [22]    = staticHoldThresh [cm/s] (0 = �ر�)
 *   [23]    = dgnssTimeout [s] (60)
 *   [24]    = cnoThreshNumSVs (0)
 *   [25]    = cnoThresh [dBHz] (25)
 *   [26..35]= reserved (ȫ 0)
 */
static void ublox_cfg_nav5(const t0009_config_t* cfg)
{
    uint8_t p[36];
    memset(p, 0, sizeof(p));

    p[0]  = 0xFF; p[1]  = 0xFF;                       /* mask: ȫ��Ӧ�� */
    p[2]  = (uint8_t)cfg->dyn_model;                   /* ��̬ƽ̨ģ�� */
    p[3]  = cfg->fix_mode;                             /* ��λģʽ (3=�Զ�2D/3D) */
    /* fixedAlt = 0 (��2Dģʽʹ��, 3Dģʽ�´�ֵ������) */
    p[4]  = 0x00; p[5]  = 0x00; p[6]  = 0x00; p[7]  = 0x00;
    /* fixedAltVar = 10000 cm^2 (sigma = 1m) */
    p[8]  = 0x10; p[9]  = 0x27; p[10] = 0x00; p[11] = 0x00;
    p[12] = cfg->min_elev_deg;                         /* ����������� */
    p[13] = 0x00;                                       /* drLimit (������) */
    p[14] = 0xFA; p[15] = 0x00;                        /* pDOP = 250 (25.0) */
    p[16] = 0xFA; p[17] = 0x00;                        /* tDOP = 250 (25.0) */
    p[18] = 0x64; p[19] = 0x00;                        /* pAcc = 100 */
    p[20] = 0x5E; p[21] = 0x01;                        /* tAcc = 350 */
    p[22] = 0x00;                                       /* staticHoldThresh [cm/s] */
    p[23] = 60;                                         /* dgnssTimeout [s] */
    p[24] = 0x00;                                       /* cnoThreshNumSVs */
    p[25] = cfg->cno_thresh_dbhz;                      /* C/N0 ��ֵ [dBHz] */
    /* reserved: 10 �ֽ� (ȫ 0, �� memset ��֤) */
    /* p[26..35] = 0 */

    ublox_send_frame(UBX_CLASS_CFG, UBX_CFG_NAV5, p, sizeof(p));
}

/**
 * @brief UBX-CFG-MSG: ʹ��/����ָ����Ϣ�����
 * @param msg_class  Ŀ����Ϣ���
 * @param msg_id     Ŀ����Ϣ ID
 * @param rate       ������� (0=����, 1=ÿ�β������)
 *
 * ��Ч�غɲ��� (3 �ֽ�):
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
 * 5. ��Ч�غɽ��� (���밲ȫ)
 * ========================================================================= */

/**
 * @brief ��ԭʼ�ֽڻ��������� UBX-NAV-PVT ��Ч�غ�
 *
 * ��ȫʹ�� memcpy ���߸�ʽƫ������ȡ�ֶ�, ����ṹ��ӳ��.
 * ���ױ��� AURIX/TASKING ƽ̨��֧�� #pragma pack(1) �Ķ�������.
 *
 * ��λת������ ubox.c.tmp ublox_payload_decode:
 *   lat/lon: 1e-7 deg �� deg
 *   hMSL:    mm �� m
 *   velN/E/D: mm/s �� m/s
 *   gSpeed:  mm/s �� m/s
 *   heading: 1e-5 deg �� deg
 *   hAcc/vAcc: mm �� m
 *   sAcc:    mm/s �� m/s
 *   cAcc:    1e-5 deg �� deg
 */
static void ublox_decode_pvt(t0009_t* dev)
{
    const uint8_t* buf = dev->payload_buf;

    /* ---- �����Ϣ���� ---- */
    if (dev->msg_class != UBX_CLASS_NAV || dev->msg_id != UBX_NAV_PVT)
        return;

    /* ---- ԭʼֵ��ȡ (�߸�ʽƫ���� + memcpy, ���밲ȫ) ---- */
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

    /* ---- ���ֽ��ֶ�ֱ�Ӷ�ȡ (uint8_t ��Ȼ����) ---- */
    uint8_t  fixType = buf[UBX_PVT_OFF_FIX_TYPE];
    uint8_t  numSV   = buf[UBX_PVT_OFF_NUM_SV];
    uint16_t year    = buf_get_u16le(buf, UBX_PVT_OFF_YEAR);
    uint8_t  month   = buf[UBX_PVT_OFF_MONTH];
    uint8_t  day     = buf[UBX_PVT_OFF_DAY];
    uint8_t  hour    = buf[UBX_PVT_OFF_HOUR];
    uint8_t  min     = buf[UBX_PVT_OFF_MIN];
    uint8_t  sec     = buf[UBX_PVT_OFF_SEC];

    /* ---- ��λת��: ԭʼֵ �� SI (���� ubox.c.tmp ublox_payload_decode) ---- */
    dev->data.time      = (float)iTOW / 1000.0f;          /* ms �� s */
    dev->data.latitude  = (double)lat_raw * 1e-7;         /* 1e-7 deg �� deg */
    dev->data.longitude = (double)lon_raw * 1e-7;
    dev->data.altitude  = (float)hMSL * 0.001f;           /* mm �� m */
    dev->data.h_acc     = (float)hAcc * 0.001f;           /* mm �� m */
    dev->data.v_acc     = (float)vAcc * 0.001f;
    dev->data.vel_n     = (float)velN * 0.001f;           /* mm/s �� m/s */
    dev->data.vel_e     = (float)velE * 0.001f;
    dev->data.vel_d     = (float)velD * 0.001f;
    dev->data.speed     = (float)gSpeed * 0.001f;
    dev->data.heading   = (float)heading * 1e-5f;         /* 1e-5 deg �� deg */
    dev->data.s_acc     = (float)sAcc * 0.001f;
    dev->data.c_acc     = (float)cAcc * 1e-5f;
    dev->data.fix_type  = fixType;
    dev->data.num_sv    = numSV;

    /* ---- UTC ʱ�� ---- */
    dev->utc_time.year  = year;
    dev->utc_time.month = month;
    dev->utc_time.day   = day;
    dev->utc_time.hour  = hour;
    dev->utc_time.min   = min;
    dev->utc_time.sec   = sec;

    dev->new_data = true;
}

/* =========================================================================
 * 6. UBX ֡������״̬�� (ÿ���ֽڵ���һ��, ͨ������ UART ISR)
 *
 * ״̬ת���ϸ���� ubox.c.tmp ublox_parse_char.
 * ��֮ͬ��: ��Ч�غɴ��� uint8_t ����������ֱ��ӳ�䵽�ṹ��,
 *         ���ױ��� TriCore ƽ̨ #pragma pack(1) �����õ�����.
 * ========================================================================= */

static void ublox_parse_byte(t0009_t* dev, uint8_t byte)
{
    switch (dev->parse_state) {

    /* ---- �ȴ�ͬ���ֽ� 1 (0xB5) ---- */
    case T0009_PARSE_SYNC1:
        if (byte == UBX_SYNC1)
            dev->parse_state = T0009_PARSE_SYNC2;
        break;

    /* ---- �ȴ�ͬ���ֽ� 2 (0x62) ---- */
    case T0009_PARSE_SYNC2:
        dev->parse_state = (byte == UBX_SYNC2)
                         ? T0009_PARSE_CLASS
                         : T0009_PARSE_SYNC1;
        break;

    /* ---- ��Ϣ��� (CK_A, CK_B �� CLASS �ֽڿ�ʼ�ۼ�, ��ο�ʵ�ֵ�Ч) ---- */
    case T0009_PARSE_CLASS:
        dev->msg_class       = byte;
        dev->rx_ck_a         = byte;       /* CK_A = CLASS */
        dev->rx_ck_b         = byte;       /* CK_B = CLASS (��Ч�� CK_A+=data; CK_B+=CK_A) */
        dev->parse_state     = T0009_PARSE_ID;
        break;

    /* ---- ��Ϣ ID ---- */
    case T0009_PARSE_ID:
        dev->msg_id          = byte;
        dev->rx_ck_a        += byte;
        dev->rx_ck_b        += dev->rx_ck_a;
        dev->parse_state     = T0009_PARSE_LEN1;
        break;

    /* ---- ���ȵ��ֽ� ---- */
    case T0009_PARSE_LEN1:
        dev->payload_len     = byte;
        dev->rx_ck_a        += byte;
        dev->rx_ck_b        += dev->rx_ck_a;
        dev->parse_state     = T0009_PARSE_LEN2;
        break;

    /* ---- ���ȸ��ֽ� ---- */
    case T0009_PARSE_LEN2:
        dev->payload_len    |= (uint16_t)byte << 8;
        dev->rx_ck_a        += byte;
        dev->rx_ck_b        += dev->rx_ck_a;

        /* ���ȺϷ��Լ�� (�� ubox.c.tmp һ��: >= UBLOX_MAX_PAYLOAD-1 ����) */
        if (dev->payload_len >= (UBX_MAX_PAYLOAD - 1)) {
            dev->payload_len = 0;
            dev->parse_state = T0009_PARSE_SYNC1;
        } else if (dev->payload_len > 0) {
            dev->parse_count = 0;
            dev->parse_state = T0009_PARSE_PAYLOAD;
        } else {
            /* �㳤����Ч�غ�, ֱ�ӽ���У�� */
            dev->parse_state = T0009_PARSE_CKA;
        }
        break;

    /* ---- ��Ч�غ� (�����ֽڻ�����, ����ṹ���������) ---- */
    case T0009_PARSE_PAYLOAD:
        dev->payload_buf[dev->parse_count++] = byte;
        dev->rx_ck_a        += byte;
        dev->rx_ck_b        += dev->rx_ck_a;
        if (dev->parse_count >= dev->payload_len)
            dev->parse_state = T0009_PARSE_CKA;
        break;

    /* ---- У�� CK_A ---- */
    case T0009_PARSE_CKA:
        if (byte == dev->rx_ck_a) {
            dev->parse_state = T0009_PARSE_CKB;
        } else {
            dev->parse_state  = T0009_PARSE_SYNC1;
            dev->checksum_errors++;
        }
        break;

    /* ---- У�� CK_B ---- */
    case T0009_PARSE_CKB:
        dev->parse_state = T0009_PARSE_SYNC1;
        if (byte == dev->rx_ck_b) {
            /* ֡У��ͨ��, ������Ч�غ� */
            ublox_decode_pvt(dev);
        } else {
            dev->checksum_errors++;
        }
        break;

    /* ---- �쳣״̬�ָ� ---- */
    default:
        dev->parse_state = T0009_PARSE_SYNC1;
        break;
    }
}

/* =========================================================================
 * 7. Ĭ������ (�ο� icm42688 kDefaultConfig)
 * ========================================================================= */

static const t0009_config_t kDefaultConfig = {
    .baudrate        = 115200,
    .meas_rate_ms    = 125,
    .dyn_model       = T0009_DYN_AUTOMOTIVE,
    .fix_mode        = 3,        /* �Զ� 2D/3D */
    .min_elev_deg    = 10,       /* ������� 10 �� */
    .cno_thresh_dbhz = 25,       /* C/N0 ��ֵ 25 dBHz */
};

/* =========================================================================
 * 8. ���� API ʵ��
 * ========================================================================= */

/**
 * @brief ��ʼ�� GPS ģ��
 *
 * ִ������ (���� ubox.c.tmp ublox_init):
 *   1. �ϵ�ȴ� 300ms (ģ������)
 *   2. UART Ӳ����ʼ��
 *   3. �˿����� (UBX-CFG-PRT)
 *   4. ������������ (UBX-CFG-RATE)
 *   5. ������������ (UBX-CFG-NAV5)
 *   6. ʹ�� NAV-PVT ��Ϣ (UBX-CFG-MSG, rate=1)
 *   7. ���� UART �����ж�
 */
bool t0009_init(t0009_t* dev, const t0009_config_t* config)
{
    if (!dev) return false;

    /* ---- �������� (NULL ʹ��Ĭ��ֵ) ---- */
    if (config) dev->config = *config;
    else        dev->config = kDefaultConfig;

    /* ---- �������ݺͽ�����״̬ ---- */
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

    /* ---- 1. �ϵ�ȴ� (ģ������ʱ��Լ 300ms) ---- */
    system_delay_ms(300);

    /* ---- 2. UART Ӳ����ʼ�� ---- */
    uart_init(T0009_UART, dev->config.baudrate, T0009_TX_PIN, T0009_RX_PIN);

    /* ---- 3. UART �˿����� (UBX-CFG-PRT) ---- */
    ublox_cfg_prt(dev->config.baudrate);
    system_delay_ms(5);

    /* ---- 4. �������� (UBX-CFG-RATE) ---- */
    ublox_cfg_rate(dev->config.meas_rate_ms);
    system_delay_ms(5);

    /* ---- 5. ����������� (UBX-CFG-NAV5) ---- */
    ublox_cfg_nav5(&dev->config);
    system_delay_ms(5);

    /* ---- 6. ʹ�� NAV-PVT ��Ϣ (UBX-CFG-MSG, rate=1 ÿ�����) ---- */
    ublox_cfg_msg(UBX_CLASS_NAV, UBX_NAV_PVT, 1);
    system_delay_ms(5);

    /* ---- 7. ���� UART �����ж� ---- */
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

    /* ��ȡ UART FIFO �����п����ֽڲ���������� */
    while (uart_getc(&byte)) {
        ublox_parse_byte(dev, byte);
    }
}
