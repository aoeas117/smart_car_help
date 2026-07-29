/**********************************************************************************************************************
 * \file cpu1_main.c
 * \brief Core-1 — 传感器采集 + EKF 解算 (1kHz 节拍驱动)
 *
 * 与 Core-0 的分工:
 *   Core-0:  系统时钟 + 调试串口 + 250Hz 底盘控制 + 遥测发送
 *   Core-1:  IMU/GPS 初始化 → 1kHz EKF 预测 + 200/40/20Hz 各路融合
 *
 * 执行流程:
 *   1. system_delay_ms(5000)      等待 Core-0 完成时钟/调试/底盘初始化
 *   2. sensor_init()              BLOCKING: IMU+GPS hw → 对准 → NAV
 *   3. cpu_wait_event_ready()
 *   4. 主循环 sensor_solution()   消费 CCU60_CH1 的 1kHz 节拍
 *
 * 本核独占: EKF 实例 g_ins、SPI1 (ICM-42688-P)、GPS。
 * 定时器由 Core-0 初始化, CH1 的中断经 SRC.TOS 路由到本核执行
 * (配置在 isr_config.h, 原理见 isr.c 顶部)。
 *
 * \copyright BSD 3-Clause
 *********************************************************************************************************************/
#include "zf_common_headfile.h"
#pragma section all "cpu1_dsram"

#include "icm42688.h"
#include "control_user.h"


uint8 pit_1ms_flag = 0;

void core1_main(void)
{
    disable_Watchdog();
    interrupt_global_enable(0);

    system_start();                 // 开启系统时钟

    
    system_delay_ms(5000);  // 等待0核初始化完成，避免冲突
    /* =================================================================
     *  2. 传感器初始化 + EKF 对准 (BLOCKING, ~10-25s)
     *
     *     IMU hw → GPS hw → GPS 原点+校准 → IMU 5s 静止对准 → NAV
     *     对准期间串口输出进度 (debug_init 已由 Core-0 完成)
     * ================================================================= */
     sensor_init();

    cpu_wait_event_ready();

    while (TRUE) {
//        uint32 time_start = system_getval_us();
        sensor_solution();
//        ins_mw_print();
//        uint32 time_end = system_getval_us();
//        printf("over time counts:[%d],times:[%lu]us\r\n,",
//                sensor_get_overrun(),
//                time_end - time_start);



    }
}

#pragma section all restore
