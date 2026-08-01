/**********************************************************************************************************************
 * \file cpu0_main.c
 * \brief Core-0 — 系统时钟 + 调试串口 + 底盘控制 + 遥测
 *
 * 与 Core-1 的分工:
 *   Core-0:  时钟/debug 初始化 → 底盘/遥控初始化 → 250Hz 控制中断 + 遥测循环
 *   Core-1:  传感器采集 + EKF 解算 (500Hz 节拍中断 + 主循环解算)
 *
 * ISR 调度 (归核配置见 isr_config.h, 原理说明见 isr.c 顶部):
 *   CCU60_CH0  4ms  250Hz → control_isr_ctrl()   由 CPU0 执行
 *   CCU60_CH1  2ms  500Hz → sensor_tick_isr()    由 CPU1 执行
 *
 * \copyright BSD 3-Clause
 *********************************************************************************************************************/

#include "zf_common_headfile.h"
#pragma section all "cpu0_dsram"

#include "control_user.h"
#include "ins_middleware.h"
#include "control_remote.h"


int core0_main(void)
{
    clock_init();
    debug_init();


//    printf("status:%d\r\n",g_chassis.nav_valid);
    // 控制器初始化
    control_init();

    /* 定时器初始化
     *
     * 两个通道都在 CPU0 这里初始化, 不要挪到 cpu1_main:
     *   CCU60 的 T12/T13 在同一个模块里, IfxCcu6_Timer_initModule 会写
     *   模块级共享寄存器。若 CPU1 在 CPU0 的 CH0 中断已经跑起来之后再去
     *   初始化 CH1, 会扰动正在计数的 T12。
     * 谁初始化和谁执行是两件事: 执行核由 isr_config.h 的 *_INT_SERVICE
     * (SRC 寄存器 TOS 域) 决定, CH1 已配成 IfxSrc_Tos_cpu1。
     *
     * CH1 中断会在 CPU1 还在做 EKF 对准时就开始触发, 但它只做
     * g_sensor_tick++ (见 control_user.c), 对对准过程无影响。 */
    pit_ms_init(CCU60_CH0,2);       // 2ms 500Hz → cc60_pit_ch0_isr()      @CPU0
                                    //   ISR 里 chassis_measure() 每拍都跑 (500Hz,
                                    //   编码器分辨率), control_isr_ctrl() 隔拍跑
                                    //   (250Hz = CONTROL_CTRL_RATE_HZ)。
                                    //   改这个周期必须同步改 isr.c 的分频和
                                    //   CONTROL_CTRL_RATE_HZ, 否则失控保护超时、
                                    //   mission dt、chassis_control 的 dt 全部错。
    pit_ms_init(CCU60_CH1,2);       // 2ms  500Hz → sensor_tick_isr()   @CPU1
                                    //   周期必须 = 1000 / INS_IMU_ODR_HZ,
                                    //   否则会漏采样(混叠)或重复读同一样本

    pit_ms_init(CCU61_CH0,100);     // 100ms 10Hz → remote_flag=1 (遥测节拍) @CPU0
                                    //   遥测每拍只推一种报文 (四种轮转 → 每种 2.5Hz),
                                    //   一帧约 2~4ms 阻塞串口。
                                    //   要改这个值先读 control_remote.c 的
                                    //   telemetry_push() 注释, 别直接调高 ——
                                    //   实测调高会占用无线链路airtime, 表现为
                                    //   遥控指令延迟 (台账 6.3)。

    // 等待cpu就绪
    cpu_wait_event_ready();

    while (TRUE) {

        control_loop_telemetry();

        /* 1ms 而不是原来的 200ms。
         *
         * 200ms 意味着 rcp_task_handler() 只有 5Hz —— 遥控端发指令最坏要等
         * 200ms 才被处理, 而消息队列由 UART RX 中断无上限地生产 (每帧一次
         * malloc), 发得比 5Hz 快堆就只增不减。
         *
         * 现在循环里所有重活都自带节流:
         *   rcp_task_handler()  内部有 RCP_TASK_MAX_DRAIN 上界
         *   遥测推送            由 remote_flag (20Hz 定时中断) 门控
         *   [INS] 统计打印      由 g_ctrl_tick 门控 1Hz
         * 所以这里只需要一个很小的让步延时, 不需要限制循环频率。 */
        // system_delay_ms(1);
    }
}

#pragma section all restore

// 调试PID信息
//  printf("ex:%f\t re:%f\t out:%d\r\n",remote.steer_deg, g_chassis.state.steer_angle * 57.29578f, motor_get_output_duty(&g_chassis.motor,MOTOR_CH_SERVO));
//  printf("ex:%f\t re:%f\t out:%d  \t",remote.speed_ms, g_chassis.state.speed_left,  motor_get_output_duty(&g_chassis.motor,MOTOR_CH_LEFT));
//  printf("ex:%f\t re:%f\t out:%d\r\n",remote.speed_ms, g_chassis.state.speed_right, motor_get_output_duty(&g_chassis.motor,MOTOR_CH_RIGHT));


