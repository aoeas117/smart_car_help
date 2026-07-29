/**********************************************************************************************************************
 * \file protocol_dispatcher.h
 * \brief 协议分发中间层 — ANO + RCP 双协议支持
 *
 * 帧头识别:
 *   0xAB → ANO 协议 → ano_unprase() 解析 (遥控 / 传感器)
 *   0xFF → RCP 协议 → rcp_Receive_Message() 入队 → rcp_task_handler() 消费
 *
 * 使用方式:
 *   1. protocol_init()                          — 初始化两套协议
 *   2. protocol_feed_byte(byte)                  — 逐字节喂入 (UART ISR / 任务中调用)
 *   3. protocol_task_handler()                   — RCP 消息队列处理 (主循环中调用)
 *   4. protocol_send_rcp("data", "spd_kp")       — 发送 RCP 消息
 *
 * \copyright BSD 3-Clause
 *********************************************************************************************************************/

#ifndef PROTOCOL_DISPATCHER_H_
#define PROTOCOL_DISPATCHER_H_

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* =========================================================================
 * 1. 协议类型
 * ========================================================================= */

typedef enum {
    PROTO_NONE  = 0,       /* 未识别 / 空闲 */
    PROTO_ANO   = 1,       /* ANO 协议 (0xAB 帧头) */
    PROTO_RCP   = 2,       /* RCP 协议 (0xFF 帧头) */
} proto_type_t;

/* =========================================================================
 * 2. API — 初始化
 * ========================================================================= */

/** 初始化 ANO + RCP 两套协议栈 */
void protocol_init(void);

/** 获取 RCP 管理结构体指针 (供外部注册 Category/Tag) */
void* protocol_get_rcp_admin(void);

/* =========================================================================
 * 3. API — 逐字节喂入 (UART RX ISR 中调用)
 * ========================================================================= */

/**
 * @brief 喂入一个字节, 自动识别协议并路由.
 *
 * 内部状态机:
 *   IDLE → 检测首字节 0xAB/0xFF → 按对应协议帧格式在 disp_buf 中收包
 *   → 收满一帧 → 调用 ano_unprase() 或 rcp_Receive_Message()
 *
 * @param byte  从 UART 读出的一个字节
 */
void protocol_feed_byte(uint8_t byte);

/** 获取当前正在接收的协议类型 */
proto_type_t protocol_current(void);

/* =========================================================================
 * 4. API — 任务处理 (主循环中调用)
 * ========================================================================= */

/** RCP 消息队列处理 (JSON 解析 + Category 分发) */
void protocol_task_handler(void);

/* =========================================================================
 * 5. API — 发送
 * ========================================================================= */

/**
 * @brief 发送 RCP JSON 消息
 * @param category  Category 名 (如 "data", "signal", "request")
 * @param object    Object 名 (如 "spd_kp", "mode_raw")
 *
 * 内部调用 rcp_unparse() → uart_data_framepack() → UART 发出.
 * 帧格式: 0xFF + size(2B BE) + type(json_frame=0) + JSON
 */
void protocol_send_rcp(const char* category, const char* object);

/**
 * @brief 发送 RCP 请求 (向对端请求某个 Object 的当前值)
 * @param category  目标 Category 名
 * @param object    目标 Object 名
 */
void protocol_send_rcp_request(const char* category, const char* object);

/**
 * @brief 发送 RCP 高速二进制帧 (无 JSON 开销, imu_frame)
 * @param data  数据指针
 * @param len   数据长度
 */
void protocol_send_rcp_highspeed(const char* data, unsigned short len);

/* ---- ANO 发送直接使用 ano_send.h 中的 send_ANO_xxx() 系列函数 ---- */

/* =========================================================================
 * 6. API — 诊断
 * ========================================================================= */

/**
 * @brief 读取协议帧统计计数
 * @param ano  [out] ANO 帧数 (可为 NULL)
 * @param rcp  [out] RCP 帧数 (可为 NULL)
 * @param bad  [out] 错误帧数 (可为 NULL)
 */
void protocol_get_stats(uint32_t* ano, uint32_t* rcp, uint32_t* bad);

#ifdef __cplusplus
}
#endif

#endif /* PROTOCOL_DISPATCHER_H_ */
