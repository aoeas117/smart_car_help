/**********************************************************************************************************************
 * \file control_user.c
 * \brief Top-level application loop — uses ins_middleware directly.
 *
 * 调度 (中断归核见 user/isr.c 顶部说明):
 *
 *   CPU0  CCU60_CH0 ISR  250Hz  control_isr_ctrl()
 *                               chassis_measure() → 发布轮速 → 模式分发
 *                               → chassis_control()
 *   CPU0  主循环         自由跑 control_loop_telemetry()  RCP + 遥测
 *
 *   CPU1  CCU60_CH1 ISR  1kHz   sensor_tick_isr()   仅 g_sensor_tick++
 *   CPU1  主循环         消费节拍 sensor_solution()
 *                               1kHz  ins_mw_predict()
 *                               200Hz ins_mw_vehicle_fuse()
 *                                40Hz ins_mw_odom_fuse()
 *                                20Hz ins_mw_gps_fuse()
 *
 * \copyright BSD 3-Clause
 *********************************************************************************************************************/

#include "control_user.h"
#include "control_chassis.h"

#include "zf_driver_delay.h"

#include <string.h>
#include <stdio.h>


/* =========================================================================
 * 1. Globals
 *
 *  变量按 *执行核* 分段放置。本工程 LSL 的 LCF_DEFAULT_HOST = LCF_CPU1,
 *  即默认 .data/.bss 落在 dsram1 (CPU1 的本地 DSPR)。底盘数据由 CPU0 在
 *  250Hz 中断里高频读写, 放在默认段就要每次走 SRI 总线跨核访问, 所以显式
 *  搬到 cpu0_dsram。EKF (ins_c_api.cpp 的 g_ins) 用默认段, 正好在 CPU1 本地。
 * ========================================================================= */

/* ---- CPU0 独占 ---- */
#pragma section all "cpu0_dsram"

chassis_t   g_chassis;
app_mode_t  g_app_mode = APP_MODE_INIT;

static uint16_t g_telemetry_seq = 0;

/* ---- 急停 / 失控保护状态 ----
 *  两条独立闩锁, 任一生效即急停:
 *    g_estop_manual   —— 上位机 RCP "estop" 信号触发, 只能由 RCP "arm"
 *                        信号 (control_set_estop(false)) 显式解除
 *    g_estop_linkloss —— 遥控链路超时自动触发。上电即置位 (未收到任何
 *                        遥控帧前不允许输出), 链路恢复且油门回中后自动解除
 *
 *  这些变量在 UART2 RX 中断 (prio 17)、250Hz 控制中断 (prio 30) 和
 *  主循环的 RCP 回调三处被访问, 同属 CPU0 但互相抢占, 故加 volatile。 */
static volatile bool     g_estop_manual    = false;
static volatile bool     g_estop_linkloss  = true;
static volatile bool     g_rc_link_seen    = false;

/* 时基: control_isr_ctrl() 每次进入 +1 (250Hz)。见 kconfig 中
 * RC_LINK_TIMEOUT_TICKS 的注释, 说明为什么不用 system_getval_us()。 */
static volatile uint32_t g_ctrl_tick       = 0;
static volatile uint32_t g_rc_last_rx_tick = 0;

#pragma section all restore

/* ---- CPU1 独占 (默认段 = dsram1) ----
 *  g_sensor_tick:  CPU1 的 1kHz ISR 写, CPU1 主循环读 → 必须 volatile,
 *                  否则编译器会把它缓存进寄存器, 主循环永远看不到变化。 */
static volatile uint32_t g_sensor_tick    = 0;   /* ISR 递增的节拍         */
static uint32_t          g_sensor_served  = 0;   /* 主循环已处理到的节拍   */
static uint32_t          g_sensor_overrun = 0;   /* 累计丢失的节拍数       */

/* ---- 唯一的跨核数据: 轮速 (CPU0 写 / CPU1 读) ----
 *  单个 32-bit 自然对齐访问在 TriCore 上是原子的, 读到的一定是某一拍的
 *  完整值 (可能旧一拍), 对 1D 速度融合足够, 无需加锁。 */
static volatile float    g_wheel_speed_pub = 0.0f;

/* =========================================================================
 * 2. control_init  —  BLOCKING
 * ========================================================================= */

void control_init(void)
{

    // 上电延迟1s
    printf("wait system start...");
    system_delay_ms(1000);

    // 初始化底盘
    printf("chassis init is going... [0/5]\r\n");
    if (!chassis_init(&g_chassis, NULL)) {
        return;
    }
    printf("chassis init is finished ![5/5]\r\n");


    /* ---- 2c. Remote ---- */
    printf("remote init is going... [0/5]\r\n");
    remote_init();
    printf("remore init is finished ![5/5]\r\n");

    /* ---- 默认: 初始模式, 等待传感器就绪后由外部切换 ---- */
    g_app_mode = APP_MODE_INIT;
    chassis_set_mode(&g_chassis, CHASSIS_MODE_DISABLED);

    /* ---- 失控保护初值 ----
     *  手动急停清除; 链路视为丢失, 直到真的收到第一帧遥控数据。
     *  这样上电/复位后即使 g_app_mode 被切到遥控模式, 在遥控端连上
     *  之前也不会有任何输出。 */
    g_estop_manual    = false;
    g_estop_linkloss  = true;
    g_rc_link_seen    = false;
    g_rc_last_rx_tick = g_ctrl_tick;

    /*---- 初始化灯板 -------*/
    dot_matrix_screen_init();
}

/* =========================================================================
 * 2b. 急停闩锁 + 遥控链路失控保护
 * ========================================================================= */

void control_rc_link_alive(void)
{
    /* 在 UART2 RX 中断 (prio 17) 中调用, g_ctrl_tick 由 250Hz 中断
     * (prio 30) 写。32 位对齐访问原子, 无需临界区。 */
    g_rc_last_rx_tick = g_ctrl_tick;
    g_rc_link_seen    = true;
}

bool control_rc_link_ok(void)
{
    return !g_estop_linkloss;
}

void control_set_estop(bool on)
{
    g_estop_manual = on;

    if (on) {
        chassis_estop(&g_chassis);
    } else if (!g_estop_linkloss) {
        /* 两条闩锁都清了才真正解除底盘的 state.estop */
        chassis_clear_estop(&g_chassis);
    }
}

bool control_get_estop(void)
{
    return g_estop_manual || g_estop_linkloss;
}

/**
 * failsafe_update  —  250Hz, 在 control_isr_ctrl() 开头调用
 *
 * 链路判活依据: ano_get_control_frames() 由 remote_callback() 转成
 * control_rc_link_alive() 的时间戳 (见 control_remote.c)。
 *
 * 恢复策略: 链路回来 *不* 立即放行, 必须等油门回中。否则断链前的旧油门
 * 值还留在 remote.rc_throttle 里, 一解除急停车辆会带着它突然窜出去。
 */
static void failsafe_update(void)
{
#if RC_FAILSAFE_ENABLE
    uint32_t age_ticks;

    if (!g_rc_link_seen) {
        g_estop_linkloss = true;        /* 上电后还没收到过任何遥控帧 */
        return;
    }

    /* 无符号相减, 跨 uint32 回绕结果正确 (198 天才回绕一次) */
    age_ticks = g_ctrl_tick - g_rc_last_rx_tick;

    if (age_ticks > RC_LINK_TIMEOUT_TICKS) {
        g_estop_linkloss = true;
    } else if (g_estop_linkloss) {
        int16_t thr = remote.rc_throttle;
        if (thr <= RC_THROTTLE_NEUTRAL && thr >= -RC_THROTTLE_NEUTRAL) {
            g_estop_linkloss = false;
            if (!g_estop_manual) {
                chassis_clear_estop(&g_chassis);
            }
        }
    }
#else
    g_estop_linkloss = false;
#endif
}

/* =========================================================================
 * 3. 定位子系统  —  全部运行在 CPU1
 * ========================================================================= */

void sensor_init(void)
{
    printf("=== Control Subsystem Init ===\r\n");

    /* ---- 2a. INS middleware (BLOCKING: IMU+GPS hw → align → NAV) ---- */
    if (!ins_mw_init()) {
        printf("[CTRL] FATAL: ins_mw_init failed! (check IMU, keep STILL)\r\n");
    }

    /* ---- 2b. 节拍对齐 ----
     *  CCU60_CH1 在 Core-0 初始化定时器时就开始触发了, 对准这十几秒里
     *  g_sensor_tick 已经涨了上万拍。这里把已处理位置拉到当前值, 否则
     *  第一次 sensor_solution() 会把这些拍全记成 overrun。 */
    g_sensor_served = g_sensor_tick;

    // GPS初始化
}

/* -------------------------------------------------------------------------
 *  sensor_tick_isr  —  CCU60_CH1, 1ms, 由 CPU1 执行
 *
 *  只递增节拍。不能在这里读 IMU / 动 EKF: 它会抢占正在做融合的主循环,
 *  在协方差更新中途插入一次预测。对准阶段 (sensor_init 阻塞轮询 IMU) 本
 *  ISR 也已经在跑, 只做自增所以完全无害。
 * ------------------------------------------------------------------------- */
void sensor_tick_isr(void)
{
    g_sensor_tick++;
}

/* -------------------------------------------------------------------------
 *  sensor_solution  —  CPU1 主循环, 消费 1kHz 节拍
 *
 *  每个节拍处理一次, 分频派发各路融合。1kHz 基准下:
 *      ÷5  → 200Hz  车辆运动约束 (静止检测 + 重力 + ZUPT + ZARU)
 *      ÷25 →  40Hz  轮速前向速度融合
 *      ÷50 →  20Hz  GPS 位置 + 速度 + 航向融合
 *
 *  刻意 *不* 做补帧: IMU 每 1ms 只有一个新样本, 落后时连续多次
 *  ins_mw_predict() 会把同一个样本重复积分, 姿态直接飘掉。所以落后就
 *  丢弃并记账到 g_sensor_overrun, 由 sensor_get_overrun() 观测。
 * ------------------------------------------------------------------------- */
void sensor_solution(void)
{
    uint32_t tick = g_sensor_tick;      /* 快照: 全程用同一个值判分频 */
    uint32_t behind;

    if (tick == g_sensor_served) {
        return;                         /* 这一拍的活已经干完 */
    }

    behind = tick - g_sensor_served;    /* 无符号回绕安全 */
    if (behind > 1u) {
        g_sensor_overrun += behind - 1u;
    }
    g_sensor_served = tick;

    /* ---- 1 kHz: IMU 读取 → EKF 预测 ---- */
    ins_mw_predict();

    /* ---- 200 Hz: 静止检测 + 重力 + ZUPT + ZARU ---- */
    if ((tick % 5u) == 0u) {
        ins_mw_vehicle_fuse();
    }

    /* ---- 40 Hz: 轮速融合 (轮速由 CPU0 的控制中断发布) ---- */
    if ((tick % 25u) == 0u) {
        ins_mw_odom_fuse(g_wheel_speed_pub);
    }

    /* ---- 40 Hz: GPS 位置 + 速度 + 航向融合 ---- */
    if ((tick % 25u) == 0u) {
        ins_mw_gps_fuse();
    }
}

uint32_t sensor_get_overrun(void)
{
    return g_sensor_overrun;
}

/* =========================================================================
 * 4. control_isr_ctrl  —  CCU60_CH0, 4ms / 250 Hz, 由 CPU0 执行
 *
 *  测量和控制放在同一个中断里, 顺序是 measure → dispatch → control:
 *    - 编码器 (TIM4/TIM5 增量 + SPI0 绝对) 和 g_chassis 都只被 CPU0 访问
 *    - 同一帧内先测后控, 没有跨帧相位滞后
 *    - 250Hz 读增量编码器比原来的 1kHz 分辨率更好: 1m/s 时每周期约 24 个
 *      计数 (1kHz 只有 6 个), 速度量化误差从 ~0.17m/s 降到 ~0.04m/s
 * ========================================================================= */

void control_isr_ctrl(void)
{
    /* ---- 4a. 失控保护时基 (250Hz 递增, 供链路超时判定) ---- */
    g_ctrl_tick++;

    /* ---- 4b. 传感器测量: 编码器 → 里程计 ---- */
    chassis_measure(&g_chassis);

    /* ---- 4c. 发布轮速给 CPU1 的 EKF 轮速融合 (唯一跨核数据) ---- */
    {
        bicycle_wheel_odom_t wheel_odom;
        chassis_get_wheel_odom(&g_chassis, &wheel_odom);
        g_wheel_speed_pub = wheel_odom.speed_ms;
    }

    /* ---- 4d. 失控保护: 链路超时判定 ---- */
    failsafe_update();

    /* ---- 4e. 急停优先于一切模式指令 ----
     *  放在模式分发之前统一处理, 而不是在每个 case 里重复判断:
     *  AUTO / FOLLOW 等非遥控模式同样受保护 —— 链路断了就意味着失去了
     *  人工干预手段, 自主模式更应该停下。
     *
     *  chassis_estop() 是幂等的, 每 4ms 重复调用只是重写零输出;
     *  它置的 state.estop 闩锁会让 chassis_set_mode() 拒绝离开 DISABLED,
     *  所以即使这里漏掉 return 也不会误输出, 但显式 return 更清晰。 */
    if (g_estop_manual || g_estop_linkloss) {
        chassis_estop(&g_chassis);
        return;
    }

    /* ---- 4f. Mode dispatch (控制量由 remote_callback() 预计算, 此处直接使用) ---- */
    switch (g_app_mode) {

    case APP_MODE_INIT:
        break;

    case APP_MODE_RAW_REMOTE:
        chassis_set_mode(&g_chassis, CHASSIS_MODE_DIRECT);
        chassis_set_duty(&g_chassis, remote.duty_l, remote.duty_r, remote.duty_s);
        break;

    case APP_MODE_CLOSE_REMOTE:
        chassis_set_mode(&g_chassis, CHASSIS_MODE_CLOSED_LOOP);
        chassis_set_wheel_targets(&g_chassis, remote.speed_ms, remote.steer_deg);
        break;

    case APP_MODE_STATE_REMOTE:
        chassis_set_mode(&g_chassis, CHASSIS_MODE_VELOCITY);
        chassis_set_velocity(&g_chassis, remote.v_cmd, remote.omega_cmd);
        break;

    case APP_MODE_AUTO:
        chassis_set_mode(&g_chassis, CHASSIS_MODE_AUTO);
        break;

    case APP_MODE_FOLLOW:
        chassis_set_mode(&g_chassis, CHASSIS_MODE_DISABLED);
        break;

    default:
        break;
    }

    /* ---- 4g. Chassis control (4ms @ 250Hz) ---- */
    chassis_control(&g_chassis);

}

/* =========================================================================
 * 5. control_loop_telemetry  —  20 Hz
 * ========================================================================= */

uint8 telemetry_flag = 0;

void control_loop_telemetry(void)
{
    remote_task();

    if(telemetry_flag == 1)
    {
        chassis_state_t state;
        chassis_get_state(&g_chassis, &state);

//        int16_t data[10] = {0};     /* CH0/CH1 保持 0: 上行不占用指令通道 */
//        data[2] = (int16_t)(state.speed_left  * 100.0f);
//        data[3] = (int16_t)(state.speed_right * 100.0f);
//        data[4] = (int16_t)(state.steer_angle * 100.0f);
//        data[5] = (int16_t)(state.v * 100.0f);
//        data[6] = (int16_t)(state.omega * 100.0f);
//        data[7] = (int16_t)(state.x * 100.0f);
//        data[8] = (int16_t)(state.y * 100.0f);
//        data[9] = (int16_t)(state.theta * 100.0f);
//        send_ANO_control(data);
//
//        g_telemetry_seq++;
//
//        telemetry_flag = 0;
    }
}

/* =========================================================================
 * 6. Mode Control
 * ========================================================================= */

void control_set_mode(app_mode_t mode)
{
    if (mode > APP_MODE_FOLLOW) return;

    speed_reset_all(&g_chassis.speed_ctrl);
    g_app_mode = mode;
}

app_mode_t control_get_mode(void)
{
    return g_app_mode;
}
