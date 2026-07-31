/**********************************************************************************************************************
 * \file control_remote.h
 * \brief 遥控接收 + 控制量映射 + 遥测上行 — 车辆与遥控端之间的全部交互
 *
 * ─────────────────────────── 链路结构 ───────────────────────────
 *
 *   UART2 (P33_9 TX / P33_8 RX, 115200 8N1)
 *
 *   外层一律是 RCP 传输帧:
 *       0xFF | LEN_H | LEN_L | TYPE | ...payload (LEN 字节)...
 *       TYPE=0 (json_frame) → RCP JSON 指令/参数/请求
 *       TYPE=1 (imu_frame)  → 内嵌一整帧 ANO 二进制报文
 *
 *   下行 (遥控端→车):
 *       ANO  0x40 遥控帧  → rc_throttle / rc_steer + 失控保护判活
 *       JSON signal 分类  → 急停/解锁/模式/录制/回放/倒车入库/中止
 *       JSON data   分类  → PID 增益、入库几何参数
 *       JSON request 分类 → 回读任意已注册参数
 *
 *   上行 (车→遥控端):
 *       ANO  二进制遥测 (姿态/位置/速度/底盘+任务状态), 轮转推送
 *       JSON 参数回读应答 (被 request 触发)
 *
 *   完整报文清单见 doc/REMOTE_PROTOCOL.md。
 *
 * ─────────────────────────── 执行上下文 ───────────────────────────
 *
 *   remote_callback()  UART2 RX 中断 (prio 17)  —— 只做收字节和喂协议栈
 *   remote_update()    250Hz 控制中断 (prio 30) —— RC → 控制量映射
 *   remote_task()      CPU0 主循环               —— RCP 解析 + 遥测发送
 *
 *   映射 *必须* 在 250Hz 中断里做而不是在 RX 中断里: 250Hz 中断优先级更高,
 *   会抢占 RX 中断。三个 int32 占空比写到一半被抢占, 会让左右轮和舵机取自
 *   不同帧 (原第 26 项)。放在 250Hz 中断里做, 与读取它的代码同上下文, 天然一致。
 *
 * \copyright BSD 3-Clause
 *********************************************************************************************************************/

#ifndef CONTROL_REMOTE_H_
#define CONTROL_REMOTE_H_

#include <stdint.h>
#include <stdbool.h>
#include "control_common.h"

/* =========================================================================
 * 1. 统一控制量
 * ========================================================================= */

typedef struct {

    int16_t rc_throttle;  /* ANO 遥控通道 CH0: 油门   范围 -100..100 */
    int16_t rc_steer;     /* ANO 遥控通道 CH1: 转角   范围  -80..80  */

    /* RAW_REMOTE: RC throttle/steer → PWM 占空比 */
    int32_t duty_l, duty_r, duty_s;

    /* CLOSE_REMOTE: RC throttle/steer → 轮速 + 舵角 */
    float   speed_ms;
    float   steer_deg;

    /* STATE_REMOTE: RC throttle/steer → 自行车模型 (v, ω) */
    float   v_cmd;
    float   omega_cmd;

    /* ---- PID 参数 (RCP data 分类写入, 由 remote_task() 下发到底盘) ----
     *  这几个字段只是"遥控端写进来的值", 不是"当前生效的值"。生效值在
     *  g_chassis.speed_ctrl / steer_ctrl 里, 用 chassis_get_pid_gains() 读。 */
    float   speed_kp;
    float   speed_ki;
    float   steer_kp;
    float   steer_kd;

    /* ---- 倒车入库几何参数 (RCP data 分类写入) ---- */
    float   park_radius_m;      /* 圆弧半径 R  */
    float   park_backup_m;      /* d1          */
    float   park_depth_m;       /* d2          */
    float   park_speed_ms;      /* 倒车速度    */

} remote_s;

extern remote_s remote;

/* =========================================================================
 * 2. API
 * ========================================================================= */

void remote_init(void);

/** UART2 RX 中断中调用: 只收字节喂协议栈 + 刷新链路判活时间戳 */
void remote_callback(void);

/**
 * @brief 250Hz 控制中断中调用: 按当前模式把 rc_throttle/rc_steer 映射成控制量。
 *
 * 必须在 control_isr_ctrl() 的模式分发 *之前* 调用。
 * (原来这段映射在 UART RX 中断里做, 会被本中断撕裂 —— 见文件头说明。)
 */
void remote_update(void);

/** CPU0 主循环调用: RCP 消息处理 + PID 下发 + 遥测轮转推送 */
void remote_task(void);

/** ~1Hz 诊断输出 (串口) */
void remote_print_diag(void);

/** 遥测节拍标志, 由 CCU61_CH0 定时中断置位 (见 user/isr.c)。 */
extern volatile uint8_t remote_flag;

#endif /* CONTROL_REMOTE_H_ */
