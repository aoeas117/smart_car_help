/**********************************************************************************************************************
 * \file protocol_dispatcher.c
 * \brief 协议分发中间层 — 按帧头自动路由 ANO / RCP
 *
 * 状态机 (帧组装统一在 disp_buf 中, 不再委托 uart_receive_8bit):
 *   IDLE ──(0xAB)──> ANO_DATA ──(收满)──> ano_unprase() ──> IDLE
 *   IDLE ──(0xFF)──> RCP_DATA ──(收满)──> rcp_Receive_Message() ──> IDLE
 *
 * 发送:
 *   ANO  → 直接调用 send_ANO_xxx() (ano_send.h)
 *   RCP  → protocol_send_rcp() → rcp_unparse() → uart_data_framepack()
 *
 * \copyright BSD 3-Clause
 *********************************************************************************************************************/

#include "protocol_dispatcher.h"
#include "ano_receive.h"
#include "ano_send.h"
#include "rcp_user.h"
#include "rcp_type.h"
#include <string.h>
#include <stdio.h>

/* =========================================================================
 * 1. 帧缓冲 (双协议共用, 按最大帧长分配)
 * ========================================================================= */

#define DISP_BUF_SIZE  512

static uint8_t  disp_buf[DISP_BUF_SIZE];
static uint16_t disp_idx    = 0;       /* 已收字节数 */
static uint16_t disp_paylen = 0;       /* 有效载荷长度 (从帧头解析) */
static proto_type_t disp_proto = PROTO_NONE;

/* ---- 诊断 ---- */
static uint32_t disp_ano_frames = 0;
static uint32_t disp_rcp_frames = 0;
static uint32_t disp_bad_frames = 0;

/* =========================================================================
 * 2. 初始化
 * ========================================================================= */

void protocol_init(void)
{
    disp_idx    = 0;
    disp_paylen = 0;
    disp_proto  = PROTO_NONE;

    /* 初始化 RCP 协议栈 */
    rcp_init();

    printf("[PROTO] dispatcher init OK (ANO + RCP)\r\n");
}

void* protocol_get_rcp_admin(void)
{
    extern RCP_ADMINISTRATOR* rcp_administrator;
    return (void*)rcp_administrator;
}

proto_type_t protocol_current(void)
{
    return disp_proto;
}

/* =========================================================================
 * 3. 发送 API — 按协议分发
 * ========================================================================= */

/**
 * @brief 发送 RCP JSON 消息 (Category + Object)
 * @param category  Category 名 (如 "data", "signal", "request")
 * @param object    Object 名 (如 "spd_kp", "mode_raw")
 */
void protocol_send_rcp(const char* category, const char* object)
{
    rcp_unparse(category, object);
}

/**
 * @brief 发送 RCP 请求消息 (向对端请求某个 Object 的当前值)
 * @param category  目标 Category 名
 * @param object    目标 Object 名
 */
void protocol_send_rcp_request(const char* category, const char* object)
{
    rcp_request_message(category, object);
}

/**
 * @brief 发送 RCP 高速二进制帧 (imu_frame, 无 JSON 开销)
 * @param data  数据指针
 * @param len   数据长度
 */
void protocol_send_rcp_highspeed(const char* data, unsigned short len)
{
    rcp_unparse_highspeed(data, len);
}

/* ANO 发送函数 (send_ANO_att / send_ANO_imu / send_ANO_gps / send_ANO_control / ...)
 * 由 ano_send.h 直接暴露, 应用层按需调用. */

/* =========================================================================
 * 4. 逐字节喂入 — 双协议状态机 (帧组装统一在 disp_buf 中)
 * ========================================================================= */

void protocol_feed_byte(uint8_t byte)
{
    /* ---- IDLE: 检测帧头, 存入 disp_buf[0] ---- */
    if (disp_proto == PROTO_NONE) {
        if (byte == 0xAB) {
            disp_proto  = PROTO_ANO;
            disp_idx    = 0;
            disp_paylen = 0;
            disp_buf[disp_idx++] = byte;
            return;
        }
        if (byte == 0xFF) {
            disp_proto  = PROTO_RCP;
            disp_idx    = 0;
            disp_paylen = 0;
            disp_buf[disp_idx++] = byte;
            return;
        }
        /* 非帧头字节 → 丢弃 */
        return;
    }

    /* ---- 收帧中 ---- */
    if (disp_idx >= DISP_BUF_SIZE) {
        disp_proto = PROTO_NONE;   /* 帧过长, 丢弃 */
        disp_bad_frames++;
        return;
    }

    disp_buf[disp_idx++] = byte;

    switch (disp_proto) {

    /* ================================================================
     *  ANO 帧: HEAD(1) + SRC(1) + DST(1) + ID(1) + LEN(2) + DATA + SUM(1) + ADD(1)
     *  最小帧长 8, 长度在字节 4-5 (小端 u16)
     *  收满条件: disp_idx >= paylen + 8
     * ================================================================ */
    case PROTO_ANO:
        if (disp_idx == 6) {
            disp_paylen = (uint16_t)disp_buf[4]
                        | ((uint16_t)disp_buf[5] << 8);
            if (disp_paylen > (DISP_BUF_SIZE - 8)) {
                disp_proto = PROTO_NONE;
                disp_bad_frames++;
                return;
            }
        }
        if (disp_paylen > 0 && disp_idx >= (uint16_t)(disp_paylen + 8)) {
            ano_unprase(disp_buf, (int8_t)disp_idx);
            disp_ano_frames++;
            disp_proto = PROTO_NONE;
        }
        break;

    /* ================================================================
     *  RCP 帧: HEAD(1) + SIZE_H(1) + SIZE_L(1) + TYPE(1) + DATA
     *  最小帧长 4, 长度在字节 1-2 (大端 u16)
     *  收满条件: disp_idx >= paylen + 4
     *
     *  帧头 0xFF 已存入 disp_buf[0], 后续字节依次存入:
     *    disp_buf[0] = 0xFF (帧头)
     *    disp_buf[1] = data_size 高字节
     *    disp_buf[2] = data_size 低字节
     *    disp_buf[3] = frame_type
     *    disp_buf[4..3+paylen] = 有效载荷
     * ================================================================ */
    case PROTO_RCP:
        if (disp_idx == 4) {
            disp_paylen = ((uint16_t)disp_buf[1] << 8)
                        |  (uint16_t)disp_buf[2];
            if (disp_paylen > (DISP_BUF_SIZE - 4)) {
                disp_proto = PROTO_NONE;
                disp_bad_frames++;
                return;
            }
        }
        if (disp_paylen > 0 && disp_idx >= (uint16_t)(disp_paylen + 4)) {
            uint8_t ft = disp_buf[3];
            if (ft == json_frame) {
                /* JSON 消息 → RCP 消息队列, 由 rcp_task_handler() 消费 */
                rcp_Receive_Message(disp_buf + 4, disp_paylen);
            }
            /* imu_frame / gps_frame: 预留, 后续可通过回调扩展 */
            disp_rcp_frames++;
            disp_proto = PROTO_NONE;
        }
        break;

    default:
        disp_proto = PROTO_NONE;
        break;
    }
}

/* =========================================================================
 * 5. 任务处理 (主循环中调用)
 * ========================================================================= */

void protocol_task_handler(void)
{
    rcp_task_handler();
}

/* =========================================================================
 * 6. 诊断
 * ========================================================================= */

/**
 * @brief 读取协议帧统计计数
 * @param ano  [out] ANO 帧数 (可为 NULL)
 * @param rcp  [out] RCP 帧数 (可为 NULL)
 * @param bad  [out] 错误帧数 (可为 NULL)
 */
void protocol_get_stats(uint32_t* ano, uint32_t* rcp, uint32_t* bad)
{
    if (ano) *ano = disp_ano_frames;
    if (rcp) *rcp = disp_rcp_frames;
    if (bad) *bad = disp_bad_frames;
}
