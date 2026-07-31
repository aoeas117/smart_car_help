/**********************************************************************************************************************
 * \file control_remote.c
 * \brief 遥控接收 — 使用 protocol_dispatcher 分发 ANO + RCP (UART2)
 *
 * 架构:
 *   UART2 RX ISR → remote_callback() → protocol_feed_byte() 逐字节喂入
 *   → dispatcher 按帧头自动路由:
 *       0xAB → ANO → ano_unprase() → control_unprase() → rc_throttle / rc_steer
 *       0xFF → RCP → rcp 消息队列 → rcp_task_handler()
 *
 * \copyright BSD 3-Clause
 *********************************************************************************************************************/

#include "control_remote.h"

#include "control_user.h"

#include "ano_receive.h"
#include "rcp_user.h"
#include "zf_driver_uart.h"
#include <stdio.h>


// remote_s 结构体包含所有应用模式需要的控制量, 由 remote_task() 在每个控制周期统一计算全部字段, control_isr_ctrl() 直接取用, 不再做中转映射.
remote_s remote;


/* ---- RCP 信号回调: 上位机发 "mode" 信号 → 模式+1, 计满回 INIT ---- */
static void rcp_estop(void* arg)
{
    (void)arg;
    /* 走应用层闩锁, 不要直接调 chassis_estop():
     * 闩锁才能被 control_isr_ctrl() 每周期看到, 并且能被 "arm" 解除。 */
    control_set_estop(true);
}

/* 解除手动急停 (轻量, 推荐用这个而不是 "reset")。
 * 只清手动闩锁; 链路闩锁不受影响 —— 遥控端没连上、或油门没回中之前
 * 依然不会有输出, 所以不存在"一按就窜"的风险。 */
static void rcp_arm(void* arg)
{
    (void)arg;
    control_set_estop(false);
}

static void rcp_reset(void* arg)
{
    (void)arg;
    /* 注意: control_init() 内部会再调一次 remote_init() → rcp_init(),
     * 那会重新分配整个 RCP 管理结构 (旧的泄漏, 且我们此刻正运行在旧结构
     * 的回调里)。这是本函数固有的隐患, 日常解除急停请用 "arm" 信号。 */
    control_init();
    control_set_estop(false);
}

static void rcp_flash_store(void* arg)
{
    (void) arg;
}

static void rcp_mode_change(void* arg)
{
    (void)arg;
    app_mode_t next = (app_mode_t)((int)control_get_mode() + 1);
    if (next > APP_MODE_FOLLOW) {
        next = APP_MODE_INIT;
    }
    control_set_mode(next);
}

/* =========================================================================
 *  remote_init  —  初始化协议栈 + 注册 ANO 通道 + RCP 信号
 * ========================================================================= */

void remote_init(void)
{
    printf("[remote 0/4] >>> uart init is going... \r\n");
    uart_init(UART_2, 115200, UART2_TX_P33_9, UART2_RX_P33_8);
    uart_rx_interrupt(UART_2, 1);
    printf("[remote 1/4] <<< uart init is ok !\r\n");

    /* ANO 遥控通道 */
    printf("[remote 1/4] >>> ano init is going... \r\n");
    ano_set_control_ch(&remote.rc_throttle, 0);
    ano_set_control_ch(&remote.rc_steer,    1);
    printf("[remote 2/4] <<< ano init is ok !\r\n");

    /* RCP 信号通道 */
    printf("[remote 2/4] >>> rcp init is going... \r\n");
    rcp_init();
    rcp_Category_Signal_Register_Signal("mode" , "void", NULL, rcp_mode_change);
    rcp_Category_Signal_Register_Signal("estop", "void", NULL, rcp_estop);
    rcp_Category_Signal_Register_Signal("arm"  , "void", NULL, rcp_arm);
    rcp_Category_Signal_Register_Signal("reset", "void", NULL, rcp_reset);
    rcp_Category_Signal_Register_Signal("store", "void", NULL, rcp_flash_store);
    printf("[remote 3/4] <<< rcp init is ok !\r\n");

    /* RCP 参数通道 */
    printf("[remote 3/4] >>> rcp param init is going... \r\n");
    rcp_Category_Data_Register_Data("speed_kp", "float", &remote.speed_kp, 1);
    rcp_Category_Data_Register_Data("speed_ki", "float", &remote.speed_ki, 1);
    rcp_Category_Data_Register_Data("steer_kp", "float", &remote.steer_kp, 1);
    rcp_Category_Data_Register_Data("steer_kd", "float", &remote.steer_kd, 1);
    printf("[remote 4/4] <<< rcp param init is ok !\r\n");
}

/* =========================================================================
 *  remote_callback  —  UART2 RX ISR 中调用
 *
 *  所有接收字节喂入 protocol_feed_byte(), 由分发器自动处理.
 *  ANO 遥控帧解析后 rc_throttle/rc_steer 自动更新.
 * ========================================================================= */

void remote_callback(void)
{
    uint8_t byte;

    while (uart_query_byte(UART_2, &byte)) {
        uart_receive_8bit(rcp_administrator->uart_port_ad,byte);
    }

    /* ---- 链路判活: 有新的校验通过的 0x40 帧就刷新时间戳 ----
     * ano_get_control_frames() 只在 Fletcher-8 校验通过后才递增, 所以
     * 线路噪声凑出的假帧头不会把失控保护骗过去。 */
    {
        static uint32_t last_frames = 0;
        uint32_t frames = ano_get_control_frames();
        if (frames != last_frames) {
            last_frames = frames;
            control_rc_link_alive();
        }
    }

    /* RC 值或模式变化时才重新映射, 避免无变化时重复计算 */
    {
        static int16_t  last_throttle = 0;
        static int16_t  last_steer    = 0;
        if (remote.rc_throttle != last_throttle ||
            remote.rc_steer    != last_steer) {

            last_throttle = remote.rc_throttle;
            last_steer    = remote.rc_steer;

            switch (g_app_mode) {

                // rc_throttle : 0~100      rc_steer : -80~80
            case APP_MODE_RAW_REMOTE:
                remote.duty_l = (int32_t)((float)remote.rc_throttle * 20);
                remote.duty_r = (int32_t)((float)remote.rc_throttle * 20);
                remote.duty_s = (int32_t)((float)remote.rc_steer    * 20);
                break;

            case APP_MODE_CLOSE_REMOTE:
                remote.speed_ms  = (float)remote.rc_throttle * 0.01f; // 0.5m/s
                remote.steer_deg = (float)remote.rc_steer;
                break;

            case APP_MODE_STATE_REMOTE:
                remote.v_cmd     = (float)remote.rc_throttle * 0.01f; // 0.5m/s
                remote.omega_cmd = (float)remote.rc_steer    * 0.01745f;
                break;

            default:
                break;
            }
        }
    }
}

/* =========================================================================
 *  remote_print_diag  —  诊断输出, ~1Hz 调用
 * ========================================================================= */

void remote_print_diag(void)
{
    printf("[RC] thr=%d steer=%d | "
           "duty=(%ld,%ld,%ld) | "
           "spd=%.2f s_deg=%.1f | "
           "v=%.2f w=%.2f\r\n",
           (int)remote.rc_throttle, (int)remote.rc_steer,
           (long)remote.duty_l, (long)remote.duty_r, (long)remote.duty_s,
           (double)remote.speed_ms, (double)remote.steer_deg,
           (double)remote.v_cmd, (double)remote.omega_cmd);
}


/* =========================================================================
 *  remote_task  —  主循环调用
 * ========================================================================= */

uint8_t remote_flag;

void remote_task(void)
{


    rcp_task_handler();

    /* 发布底盘状态
     *
     * send_ANO_control() 的载荷固定 20 字节 = 10 通道 × int16, 所以这里
     * 必须给满 10 个元素并且 *全部初始化*。原来声明的是未初始化的
     * int16_t data[20], 只填了 [2..9], 于是 CH0/CH1 每帧都把栈上的随机
     * 数据发了出去 —— 而 CH0/CH1 在本协议里正好是油门和转角通道。 */

    if(remote_flag!=0) {

//        ins_mw_print();
//
//        ins_mw_print();

        chassis_state_t state;
        chassis_get_state(&g_chassis, &state);
//        printf("x:%f, y:%f, z:%f \r\n",
//                state.x,state.y,state.theta);

        extern chassis_t   g_chassis;
        printf("chassis: %f\r\n",g_chassis.encoder.phy.angle_deg);
        float x, y, theta;
        nav_pose_get(&x,&y,&theta);
//        printf("x_pos:%f, y_pos:%f, theta:%f\r\n",x,y,theta);

        int16_t data[10] = {0};     /* CH0/CH1 保持 0: 上行不占用指令通道 */
        data[2] = (int16_t)(state.speed_left  * 100.0f);
        data[3] = (int16_t)(state.speed_right * 100.0f);
        data[4] = (int16_t)(state.steer_angle * 100.0f);
        data[5] = (int16_t)(state.v * 100.0f);

        data[6] = (int16_t)(theta* 100.0f);
        data[7] = (int16_t)(x    * 100.0f);
        data[8] = (int16_t)(y    * 100.0f);
        data[9] = 120;//(int16_t)(state.theta * 100.0f);
        send_ANO_control(data);
        remote_flag = 0;
////        printf("%d\r\n",g_app_mode);

//        chassis_state_t state;

    }



}
