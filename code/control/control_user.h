/**********************************************************************************************************************
 * \file control_user.h
 * \brief Top-level application loop — mode state machine + task scheduling.
 *
 * Uses ins_middleware directly (no nav_location / control_attitude wrappers).
 *
 * ─────────────────────────── 双核分工 ───────────────────────────
 *
 *  CPU0 (底盘核)                          CPU1 (定位核)
 *  ─────────────────────────────────────  ─────────────────────────────────
 *  control_init()      BLOCKING            sensor_init()      BLOCKING
 *    chassis + remote                        ins_mw_init(): IMU/GPS/对准
 *
 *  ┌ CCU60_CH0 ISR  4ms / 250Hz ┐         ┌ CCU60_CH1 ISR 2ms / 500Hz ┐
 *  │ control_isr_ctrl()          │         │ sensor_tick_isr()          │
 *  │   chassis_measure()  编码器 │         │   g_sensor_tick++  (仅计数)│
 *  │   发布 g_wheel_speed_pub    │         └───────────────────────────┘
 *  │   模式分发                  │         ┌ while(1) 消费节拍 ────────┐
 *  │   chassis_control() PID+PWM │         │ sensor_solution()         │
 *  └────────────────────────────┘         │   ins_mw_predict()  500Hz │
 *  ┌ while(1) 自由跑 ───────────┐         │   [÷5]  vehicle_fuse 100Hz│
 *  │ control_loop_telemetry()    │         │   [÷10] odom_fuse     50Hz│
 *  │   remote_task(): RCP + 遥测 │         │   [÷25] gps_fuse      20Hz│
 *  └────────────────────────────┘         └───────────────────────────┘
 *
 *  EKF 只被 CPU1 的主循环访问 (ISR 不碰), 底盘只被 CPU0 访问。
 *  唯一跨核数据是 g_wheel_speed_pub。中断归核的配置见 user/isr.c 顶部。
 *
 * \copyright BSD 3-Clause
 *********************************************************************************************************************/

#ifndef CONTROL_USER_H_
#define CONTROL_USER_H_

#include "control_common.h"
#include "control_chassis.h"
#include "control_remote.h"
#include "ins_middleware.h"
#include "control_pid.h"
#include "control_fuzzy.h"
#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    APP_MODE_INIT         = 0,   /* 初始化, 等待传感器就绪            */
    APP_MODE_RAW_REMOTE   = 1,   /* 直接 PWM 遥控 (无闭环)           */
    APP_MODE_CLOSE_REMOTE = 2,   /* 轮速 + 舵角闭环遥控              */
    APP_MODE_STATE_REMOTE = 3,   /* (v,ω) 自行车模型遥控             */
    APP_MODE_AUTO         = 4,   /* 自主路径跟踪                     */
    APP_MODE_FOLLOW       = 5,   /* 跟随控制 (保留接口)              */
} app_mode_t;

extern chassis_t   g_chassis;
extern app_mode_t  g_app_mode;

/* ---- CPU0: 底盘 ---- */
void      control_init(void);           // 控制器初始化 (CPU0, BLOCKING)
void      control_isr_ctrl(void);       // 250Hz 控制中断 (CPU0 上下文)
void      control_loop_telemetry(void); // 通讯循环 (CPU0 主循环)

/* ---- CPU1: 定位 ---- */
void      sensor_init(void);            // 传感器初始化 (CPU1, BLOCKING)
void      sensor_tick_isr(void);        // 500Hz 节拍中断 (CPU1 上下文, 仅计数)
void      sensor_solution(void);        // 传感器解算 (CPU1 主循环, 消费节拍)

/** 取 sensor_solution() 累计丢失的 500Hz 节拍数 (解算跟不上时增长, 正常应为 0) */
uint32_t  sensor_get_overrun(void);

/**
 * @brief  取定位解算的性能统计。
 *
 * @param overrun [out] 累计丢失节拍数 (只增不减)
 * @param max_us  [out] 上一个观测窗口内 sensor_solution() 单次耗时峰值 [us],
 *                      **读后清零** —— 下次拿到的是这次调用之后的新峰值
 *
 * 必须由 **CPU0** 调用并输出, 不要在 CPU1 里 printf:
 * printf 全程阻塞串口 (115200 下每字节 86.8us, 一条 60 字节的信息 = 5.2ms),
 * 在 CPU1 打一条就等于丢 2~3 个 500Hz 节拍, 测出来的是被测量本身破坏过的值。
 *
 * 判读: max_us 应远小于节拍周期 (500Hz → 2000us); overrun 应保持不变。
 */
void      sensor_get_stats(uint32_t* overrun, uint32_t* max_us);

/**
 * @brief  取 CPU1 发布的导航位姿 (CPU0 调用)。
 *
 * 坐标系: 平面 NED —— x=北, y=东, theta 为 NED yaw (CW 为正, [-π,π])。
 * 与 bicycle_forward() / path_update() 的约定一致, 调用方不要再转一次。
 * 直接取 EKF 的 NED 输出, 不再做 ENU 转换, 见 control_user.c 的
 * nav_pose_publish()。
 *
 * @return true  = 位姿有效 (EKF 已对准并在导航态), 输出参数已填
 *         false = 无效 (未对准 / seqlock 重试超限), **输出参数内容未定义**,
 *                 调用方必须当作没有位姿处理 (停车), 不能沿用上一次的值
 */
bool      nav_pose_get(float* x, float* y, float* theta);

/** 请求将当前导航位姿复位为零点 (CPU0 调用，CPU1 消费)。
 *  由 RCP "location" 信号触发。 */
void      nav_pose_reset(void);

void      control_set_mode(app_mode_t mode);
app_mode_t control_get_mode(void);

/* =========================================================================
 *  急停 / 遥控链路失控保护
 *
 *  两条独立闩锁, 任一生效即急停 (control_get_estop() 返回真):
 *    手动闩锁   —— RCP "estop" 信号置位, RCP "arm" 信号解除
 *    链路闩锁   —— 超过 RC_LINK_TIMEOUT_MS 没收到有效遥控帧自动置位;
 *                  上电即为置位态, 链路恢复且油门回中后自动解除
 *
 *  急停在 control_isr_ctrl() 里优先于一切模式指令, 对所有模式生效
 *  (含 AUTO)。参数见 control_kconfig.h 第 10 节。
 * ========================================================================= */

/** 置/清手动急停闩锁。置位会立即 chassis_estop()。 */
void      control_set_estop(bool on);

/** 任一闩锁生效即为真。 */
bool      control_get_estop(void);

/** 收到校验通过的遥控帧时调用, 刷新链路时间戳 (在 UART2 RX 中断中)。 */
void      control_rc_link_alive(void);

/** 遥控链路是否在线 (链路闩锁未置位)。 */
bool      control_rc_link_ok(void);

#ifdef __cplusplus
}
#endif

#endif /* CONTROL_USER_H_ */
