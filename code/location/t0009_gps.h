/**********************************************************************************************************************
 * \file t0009_gps.h
 * \brief Micoair T0009 (u-blox M9140) GPS 模组 — UBX 协议驱动
 *
 * 硬件接口: UART_2, 115200 bps, 中断接收
 * 输出格式: UBX-NAV-PVT (位置/速度/时间/精度)
 *
 * 设计参考:
 *   - icm42688.h 驱动风格 (设备句柄 + 配置结构体 + 原始/物理数据分离)
 *   - u-blox M9 协议规范 (UBX-NAV-PVT 92 字节有效载荷)
 *
 * 注意事项 (AURIX/TASKING 平台):
 *   - TriCore 平台不支持 #pragma pack(1) 单字节对齐
 *   - 本驱动使用 uint8_t 缓冲区 + memcpy 偏移量提取字段, 完全避免对齐问题
 *   - 所有多字节字段均为小端序 (little-endian), 与 u-blox 线格式一致
 *
 * \copyright BSD 3-Clause
 *********************************************************************************************************************/

#ifndef T0009_GPS_H_
#define T0009_GPS_H_

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* =========================================================================
 * 1. UBX 协议常量
 * ========================================================================= */

#define UBX_SYNC1              0xB5    /* 帧头同步字节 1 */
#define UBX_SYNC2              0x62    /* 帧头同步字节 2 */

/* ---- 消息类别 ---- */
#define UBX_CLASS_NAV          0x01    /* 导航消息 */
#define UBX_CLASS_RXM          0x02    /* 接收机管理 */
#define UBX_CLASS_ACK          0x05    /* 确认/否认 */
#define UBX_CLASS_CFG          0x06    /* 配置消息 */
#define UBX_CLASS_MON          0x0A    /* 监控消息 */
#define UBX_CLASS_TIM          0x0D    /* 时间同步 */

/* ---- NAV 消息 ID ---- */
#define UBX_NAV_PVT            0x07    /* 位置/速度/时间解算 */
#define UBX_NAV_DOP            0x04    /* 精度因子 */
#define UBX_NAV_SOL            0x06    /* 导航解算 (遗留) */
#define UBX_NAV_VELNED         0x12    /* NED 速度 */
#define UBX_NAV_TIMEUTC        0x21    /* UTC 时间 */
#define UBX_NAV_SVINFO         0x30    /* 卫星信息 */

/* ---- ACK 消息 ID ---- */
#define UBX_ACK_NAK            0x00    /* 否认 */
#define UBX_ACK_ACK            0x01    /* 确认 */

/* ---- CFG 消息 ID ---- */
#define UBX_CFG_PRT            0x00    /* 端口配置 */
#define UBX_CFG_MSG            0x01    /* 消息使能 */
#define UBX_CFG_RATE           0x08    /* 测量速率 */
#define UBX_CFG_NAV5           0x24    /* 导航引擎配置 */

#define UBX_MAX_PAYLOAD        256     /* 最大有效载荷字节数 */

/* =========================================================================
 * 2. UBX-NAV-PVT 有效载荷字段偏移量 (线格式, 小端序)
 *
 * 注意: 这些是线格式的字节偏移量, 不是 C 结构体成员偏移量!
 *       使用 memcpy 从 uint8_t 缓冲区按偏移量提取, 完全避免字节对齐问题.
 *       u-blox M9 NAV-PVT 有效载荷共 92 字节 (含 8 字节保留字段).
 * ========================================================================= */

#define UBX_PVT_OFF_ITOW       0   /* U4: GPS 周内时 [ms] */
#define UBX_PVT_OFF_YEAR       4   /* U2: 年份 (UTC) */
#define UBX_PVT_OFF_MONTH      6   /* U1: 月份 1..12 */
#define UBX_PVT_OFF_DAY        7   /* U1: 日期 1..31 */
#define UBX_PVT_OFF_HOUR       8   /* U1: 小时 0..23 */
#define UBX_PVT_OFF_MIN        9   /* U1: 分钟 0..59 */
#define UBX_PVT_OFF_SEC        10  /* U1: 秒 0..60 */
#define UBX_PVT_OFF_VALID      11  /* U1: 有效性标志 */
#define UBX_PVT_OFF_TACC       12  /* U4: 时间精度 [ns] */
#define UBX_PVT_OFF_NANO       16  /* I4: 秒的小数部分 [ns] */
#define UBX_PVT_OFF_FIX_TYPE   20  /* U1: GNSS 定位类型 */
#define UBX_PVT_OFF_FLAGS      21  /* U1: 定位状态标志 */
#define UBX_PVT_OFF_FLAGS2     22  /* U1: 附加标志 */
#define UBX_PVT_OFF_NUM_SV     23  /* U1: 使用的卫星数量 */
#define UBX_PVT_OFF_LON        24  /* I4: 经度 [1e-7 deg] */
#define UBX_PVT_OFF_LAT        28  /* I4: 纬度 [1e-7 deg] */
#define UBX_PVT_OFF_HEIGHT     32  /* I4: 椭球面高度 [mm] */
#define UBX_PVT_OFF_HMSL       36  /* I4: 平均海平面高度 [mm] */
#define UBX_PVT_OFF_HACC       40  /* U4: 水平精度 [mm] */
#define UBX_PVT_OFF_VACC       44  /* U4: 垂直精度 [mm] */
#define UBX_PVT_OFF_VELN       48  /* I4: NED 北向速度 [mm/s] */
#define UBX_PVT_OFF_VELE       52  /* I4: NED 东向速度 [mm/s] */
#define UBX_PVT_OFF_VELD       56  /* I4: NED 地向速度 [mm/s] */
#define UBX_PVT_OFF_GSPEED     60  /* I4: 地面速度 2D [mm/s] */
#define UBX_PVT_OFF_HEADING    64  /* I4: 航向角 2D [1e-5 deg] */
#define UBX_PVT_OFF_SACC       68  /* U4: 速度精度 [mm/s] */
#define UBX_PVT_OFF_CACC       72  /* U4: 航向精度 [1e-5 deg] */
#define UBX_PVT_OFF_PDOP       76  /* U2: 位置 DOP [0.01] */

/* =========================================================================
 * 3. 配置枚举类型
 * ========================================================================= */

/** @brief 平台动态模型 (UBX-CFG-NAV5 dynModel) */
typedef enum {
    T0009_DYN_PORTABLE    = 0,    /* 便携式 (默认) */
    T0009_DYN_STATIONARY  = 2,    /* 静止 */
    T0009_DYN_PEDESTRIAN  = 3,    /* 行人 */
    T0009_DYN_AUTOMOTIVE  = 4,    /* 车载 */
    T0009_DYN_SEA         = 5,    /* 海上 */
    T0009_DYN_AIRBORNE_1G = 6,    /* 空中 <1g */
    T0009_DYN_AIRBORNE_2G = 7,    /* 空中 <2g (无人机推荐) */
    T0009_DYN_AIRBORNE_4G = 8,    /* 空中 <4g */
} t0009_dyn_model_t;

/** @brief GNSS 定位类型 (UBX-NAV-PVT fixType) */
typedef enum {
    T0009_FIX_NO_FIX    = 0,      /* 无定位 */
    T0009_FIX_DEAD_RECK = 1,      /* 仅航位推算 */
    T0009_FIX_2D        = 2,      /* 2D 定位 */
    T0009_FIX_3D        = 3,      /* 3D 定位 */
    T0009_FIX_GNSS_DR   = 4,      /* GNSS + 航位推算 */
    T0009_FIX_TIME_ONLY = 5,      /* 仅时间 */
} t0009_fix_type_t;

/** @brief UBX 帧解析器状态机 */
typedef enum {
    T0009_PARSE_SYNC1   = 0,      /* 等待同步字节1 (0xB5) */
    T0009_PARSE_SYNC2   = 1,      /* 等待同步字节2 (0x62) */
    T0009_PARSE_CLASS   = 2,      /* 接收消息类别 */
    T0009_PARSE_ID      = 3,      /* 接收消息 ID */
    T0009_PARSE_LEN1    = 4,      /* 接收长度低字节 */
    T0009_PARSE_LEN2    = 5,      /* 接收长度高字节 */
    T0009_PARSE_PAYLOAD = 6,      /* 接收有效载荷 */
    T0009_PARSE_CKA     = 7,      /* 校验 CK_A */
    T0009_PARSE_CKB     = 8,      /* 校验 CK_B */
} t0009_parse_state_t;

/* =========================================================================
 * 4. 配置结构体 (参考 icm42688_config_t)
 * ========================================================================= */

typedef struct {
    uint32_t          baudrate;         /* UART 波特率 (默认 115200) */
    uint16_t          meas_rate_ms;     /* 测量间隔 [ms] (默认 125, 即 8 Hz) */
    t0009_dyn_model_t dyn_model;        /* 动态平台模型 */
    uint8_t           fix_mode;         /* 定位模式: 1=仅2D, 2=仅3D, 3=自动2D/3D */
    uint8_t           min_elev_deg;     /* 最低卫星仰角 [deg] (默认 10) */
    uint8_t           cno_thresh_dbhz;  /* C/N0 阈值 [dBHz] (默认 25) */
} t0009_config_t;

/* =========================================================================
 * 5. 物理数据 (已转换为 SI 单位, 参考 icm42688_phy_data_t)
 * ========================================================================= */

typedef struct {
    float    time;               /* GPS 周内时 [s] */
    double   latitude;           /* 纬度 [deg] */
    double   longitude;          /* 经度 [deg] */
    float    altitude;           /* 平均海平面高度 [m] */
    float    vel_n;              /* NED 北向速度 [m/s] */
    float    vel_e;              /* NED 东向速度 [m/s] */
    float    vel_d;              /* NED 地向速度 [m/s] */
    float    speed;              /* 地面速度 (2D) [m/s] */
    float    heading;            /* 航向角 (2D) [deg] */
    float    h_acc;              /* 水平定位精度 [m] */
    float    v_acc;              /* 垂直定位精度 [m] */
    float    s_acc;              /* 速度精度 [m/s] */
    float    c_acc;              /* 航向精度 [deg] */
    uint8_t  fix_type;           /* GNSS 定位类型 (见 t0009_fix_type_t) */
    uint8_t  num_sv;             /* 使用的卫星数量 */
} GPS_DATA_t;

typedef struct {
    uint16_t year;               /* 年份 (UTC) */
    uint8_t  month;              /* 月份 1..12 */
    uint8_t  day;                /* 日期 1..31 */
    uint8_t  hour;               /* 小时 0..23 */
    uint8_t  min;                /* 分钟 0..59 */
    uint8_t  sec;                /* 秒 0..60 */
} UTC_TIME_t;

/* =========================================================================
 * 6. 设备句柄 (参考 icm42688_t)
 * ========================================================================= */

typedef struct {
    t0009_config_t config;               /* 当前配置 */

    /* ---- 帧解析器状态机 ---- */
    t0009_parse_state_t parse_state;     /* 当前解析状态 */
    uint16_t             parse_count;    /* 有效载荷已接收字节数 */
    uint16_t             payload_len;    /* 当前帧有效载荷长度 */
    uint8_t              msg_class;      /* 当前帧消息类别 */
    uint8_t              msg_id;         /* 当前帧消息 ID */
    uint8_t              rx_ck_a;        /* 接收校验和 CK_A (Fletcher) */
    uint8_t              rx_ck_b;        /* 接收校验和 CK_B */
    uint16_t             checksum_errors;/* 校验和错误累计 */

    /* ---- 原始有效载荷缓冲区 (避免结构体对齐问题) ---- */
    uint8_t              payload_buf[UBX_MAX_PAYLOAD];

    /* ---- 最新解码数据 ---- */
    GPS_DATA_t           data;           /* 最新 GPS 物理数据 */
    UTC_TIME_t           utc_time;       /* 最新 UTC 时间 */
    volatile bool        new_data;       /* 新数据就绪标志 (ISR 置位, 主循环清除) */
} t0009_t;

/* =========================================================================
 * 7. 公开 API (参考 icm42688 API 风格)
 * ========================================================================= */

/**
 * @brief 初始化 GPS 模组 (波特率配置 + 导航引擎配置 + 消息使能)
 * @param dev     设备句柄指针 (调用者分配)
 * @param config  配置参数指针 (传 NULL 使用默认配置)
 * @return true 初始化成功, false 参数无效
 */
bool t0009_init(t0009_t* dev, const t0009_config_t* config);

/**
 * @brief 检查是否有新的 PVT 数据就绪 (读取后自动清零)
 * @param dev  设备句柄指针
 * @return true 有新数据
 */
bool t0009_data_ready(t0009_t* dev);

/**
 * @brief 获取最新的 PVT 物理数据 (深拷贝)
 * @param dev  设备句柄指针
 * @param pvt  输出数据指针 (调用者分配)
 * @return true 拷贝成功, false 参数无效
 */
bool t0009_get_pvt(const t0009_t* dev, GPS_DATA_t* pvt);

/**
 * @brief 获取最新的 UTC 时间 (深拷贝)
 * @param dev  设备句柄指针
 * @param t    输出时间指针 (调用者分配)
 */
void t0009_get_utc_time(const t0009_t* dev, UTC_TIME_t* t);

/**
 * @brief 查询累计的校验和错误次数
 * @param dev  设备句柄指针
 * @return 校验和错误次数
 */
uint16_t t0009_checksum_errors(const t0009_t* dev);

/**
 * @brief UART 中断服务例程 (放入硬件 UART ISR 中调用)
 * @param dev  设备句柄指针
 *
 * 使用方式:
 *   void UART2_IRQHandler(void) {
 *       t0009_uart_isr(&g_gps);
 *   }
 */
void t0009_uart_isr(t0009_t* dev);

#ifdef __cplusplus
}
#endif

#endif /* T0009_GPS_H_ */
