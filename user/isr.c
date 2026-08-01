/*********************************************************************************************************************
 * TC264 SEEKFREE Library -- ISR (Interrupt Service Routines)
 * Copyright (c) 2022 SEEKFREE
 * Platform: TC264D  IDE: ADS v1.10.2
 ********************************************************************************************************************/

#include "isr_config.h"
#include "isr.h"

#include "control_user.h"
#include "ins_middleware.h"

// Global interrupt must be enabled via interrupt_global_enable(0) in main()

/* =====================================================================
 *                        中断执行核分配
 * =====================================================================
 *
 * 1) IFX_INTERRUPT(isr, vectabNum, prio) 的 vectabNum 是 *向量表编号*,
 *    不是执行核编号。本工程 Lcf_Tasking_Tricore_Tc.lsl 里:
 *
 *        "__INTTAB_CPU0" = (LCF_INTVEC0_START);   // 0x800F4000
 *        "__INTTAB_CPU1" = (LCF_INTVEC0_START);   // 同一地址
 *        group int_tab_tc0 { #include "inttab0.lsl" }   // 只有这一组
 *
 *    两个核的 BIV 指向同一张向量表, 而且只有 tc0 那一组被链接。
 *    所以 vectabNum 必须一律保持 0 —— 若改成 1, 编译器会把向量条目放进
 *    .text.inttab_cpu1_* 段, 而 LSL 从不 select 该段, 条目直接丢失,
 *    取中断时跳到未初始化地址 → 跑飞。
 *
 * 2) 真正决定"这个中断由哪个核执行"的是 isr_config.h 里的 *_INT_SERVICE
 *    (IfxSrc_Tos_cpu0 / IfxSrc_Tos_cpu1), 它写进外设 SRC 寄存器的 TOS 域。
 *
 * 3) 由于两核共用一张向量表, 中断优先级号必须在 *两核合起来* 的范围内
 *    保持唯一 —— 不能因为分给了不同的核就复用同一个优先级号。
 *
 * ---------------------------------------------------------------------
 *  当前分配 (与 cpu0_main.c / cpu1_main.c 的分工一致)
 * ---------------------------------------------------------------------
 *  CCU60_CH0   4ms / 250Hz   → CPU0   底盘: 编码器测量 + PID + PWM 输出
 *  CCU60_CH1   2ms / 500Hz   → CPU1   传感器节拍 (仅计数)
 *  UART3 (GPS)               → CPU1   UBX 帧解析, 与 EKF 同核
 *  UART0/1/2, EXTI, DMA      → CPU0   调试/摄像头/遥控/ToF
 *
 *  核独占的资源 (不要跨核访问):
 *    CPU0:  g_chassis, TIM4/TIM5 增量编码器, SPI0 绝对编码器,
 *           ATOM PWM, UART0 调试, UART2 遥控 (ANO + RCP)
 *    CPU1:  EKF 实例 g_ins, SPI1 (ICM-42688-P), UART3 GPS (g_gps)
 *
 *  跨核数据只有一条: 轮速 g_wheel_speed_pub (CPU0 写 / CPU1 读,
 *  单个 32-bit 对齐访问天然原子, 见 control_user.c)。
 * ===================================================================== */

// ==================== PIT Timer Interrupts ====================

/* CPU0 — 250Hz 底盘控制帧 (测量 + 控制 + 执行器, 全部在 CPU0 本地) */
IFX_INTERRUPT(cc60_pit_ch0_isr, 0, CCU6_0_CH0_ISR_PRIORITY)
{
    interrupt_global_enable(0);
    pit_clear_flag(CCU60_CH0);

    static uint32 count = 0;
    count++;

    /* ---- 4b. 传感器测量: 编码器 → 里程计 ---- */
    chassis_measure(&g_chassis);

    if(count%2==0)
    {

        control_isr_ctrl();
    }

}

/* CPU1 — 500Hz 传感器节拍 (周期 = 1000/INS_IMU_ODR_HZ ms)。
 *
 * 这里 *只* 递增节拍计数, 不做任何 IMU 读取和 EKF 运算。原因:
 *   EKF 的预测和各路融合都在 CPU1 主循环 sensor_solution() 里执行,
 *   如果本 ISR 也去动 EKF, 它会抢占正在做融合的主循环, 在 P 矩阵
 *   更新中途插入一次预测 → 协方差被写坏。
 * 节拍计数 + 主循环消费, 既保证了 500Hz 的时基, 又保证 EKF 全程
 * 只有一个执行流在访问。 */
IFX_INTERRUPT(cc60_pit_ch1_isr, 0, CCU6_0_CH1_ISR_PRIORITY)
{
    interrupt_global_enable(0);
    pit_clear_flag(CCU60_CH1);

    sensor_tick_isr();
}

/* 遥测节拍 (50ms / 20Hz, 见 cpu0_main.c)。只置标志, 实际发送在 CPU0 主循环。
 * 不能在这里发 —— 串口写是全阻塞的, 一帧 2~4ms, 在中断里发会把 250Hz 控制
 * 中断顶掉好几拍。 */
IFX_INTERRUPT(cc61_pit_ch0_isr, 0, CCU6_1_CH0_ISR_PRIORITY)
{
    interrupt_global_enable(0);
    pit_clear_flag(CCU61_CH0);

    /* remote_flag 声明在 control_remote.h 里 (volatile uint8_t)。
     * 原来是在函数体里写 `extern uint8_t remote_flag;` —— 非 volatile 且
     * 与定义处不在同一个翻译单元做类型检查, 编译器无法发现不一致。 */
    remote_flag = 1;
}

IFX_INTERRUPT(cc61_pit_ch1_isr, 0, CCU6_1_CH1_ISR_PRIORITY)
{
    interrupt_global_enable(0);
    pit_clear_flag(CCU61_CH1);
}

// ==================== External Interrupts ====================

// ch0 & ch4 share one ISR
IFX_INTERRUPT(exti_ch0_ch4_isr, 0, EXTI_CH0_CH4_INT_PRIO)
{
    interrupt_global_enable(0);

    if (exti_flag_get(ERU_CH0_REQ0_P15_4)) {
        exti_flag_clear(ERU_CH0_REQ0_P15_4);
        imu660rc_callback();            // 660RC IMU INT callback
    }

    if (exti_flag_get(ERU_CH4_REQ13_P15_5)) {
        exti_flag_clear(ERU_CH4_REQ13_P15_5);
    }
}

// ch1 & ch5 share one ISR
IFX_INTERRUPT(exti_ch1_ch5_isr, 0, EXTI_CH1_CH5_INT_PRIO)
{
    interrupt_global_enable(0);

    if (exti_flag_get(ERU_CH1_REQ10_P14_3)) {
        exti_flag_clear(ERU_CH1_REQ10_P14_3);
        tof_module_exti_handler();      // ToF module INT callback
    }

    if (exti_flag_get(ERU_CH5_REQ1_P15_8)) {
        exti_flag_clear(ERU_CH5_REQ1_P15_8);
    }
}

// ch2 & ch6: camera pclk counter (handled by DMA, commented out)
// IFX_INTERRUPT(exti_ch2_ch6_isr, 0, EXTI_CH2_CH6_INT_PRIO)
// {
//     interrupt_global_enable(0);
//     if (exti_flag_get(ERU_CH2_REQ7_P00_4))  { exti_flag_clear(ERU_CH2_REQ7_P00_4); }
//     if (exti_flag_get(ERU_CH6_REQ9_P20_0))  { exti_flag_clear(ERU_CH6_REQ9_P20_0); }
// }

// ch3 & ch7 share one ISR
IFX_INTERRUPT(exti_ch3_ch7_isr, 0, EXTI_CH3_CH7_INT_PRIO)
{
    interrupt_global_enable(0);

    if (exti_flag_get(ERU_CH3_REQ6_P02_0)) {
        exti_flag_clear(ERU_CH3_REQ6_P02_0);
        camera_vsync_handler();         // camera VSYNC callback
    }

    if (exti_flag_get(ERU_CH7_REQ16_P15_1)) {
        exti_flag_clear(ERU_CH7_REQ16_P15_1);
    }
}

// ==================== DMA Interrupts ====================

IFX_INTERRUPT(dma_ch5_isr, 0, DMA_INT_PRIO)
{
    interrupt_global_enable(0);
    camera_dma_handler();               // camera DMA callback
}

// ==================== UART Interrupts ====================

// -- UART0: debug --
IFX_INTERRUPT(uart0_tx_isr, 0, UART0_TX_INT_PRIO)
{
    interrupt_global_enable(0);
}

IFX_INTERRUPT(uart0_rx_isr, 0, UART0_RX_INT_PRIO)
{
    interrupt_global_enable(0);
#if DEBUG_UART_USE_INTERRUPT
    debug_interrupr_handler();          // debug UART RX handler
#endif
}

// -- UART1: camera --
IFX_INTERRUPT(uart1_tx_isr, 0, UART1_TX_INT_PRIO)
{
    interrupt_global_enable(0);
}

IFX_INTERRUPT(uart1_rx_isr, 0, UART1_RX_INT_PRIO)
{
    interrupt_global_enable(0);
    camera_uart_handler();              // camera UART RX handler
}

// -- UART2: ANO remote --
IFX_INTERRUPT(uart2_tx_isr, 0, UART2_TX_INT_PRIO)
{
    interrupt_global_enable(0);
}

IFX_INTERRUPT(uart2_rx_isr, 0, UART2_RX_INT_PRIO)
{
    interrupt_global_enable(0);

    remote_callback();                  // ANO remote RX

    /* RCP JSON 消息队列处理 (在主循环中, 避免 ISR 中做 JSON 解析) */
//    printf("receive\r\n");

}

// -- UART3: T0009 / u-blox M9 GPS (TX P15_6, RX P15_7) --  由 CPU1 执行
IFX_INTERRUPT(uart3_tx_isr, 0, UART3_TX_INT_PRIO)
{
    interrupt_global_enable(0);
}

IFX_INTERRUPT(uart3_rx_isr, 0, UART3_RX_INT_PRIO)
{
    interrupt_global_enable(0);
    ins_mw_gps_uart_isr();              // T0009 UBX 逐字节帧解析
}

// -- UART Error Handlers --
IFX_INTERRUPT(uart0_er_isr, 0, UART0_ER_INT_PRIO)
{
    interrupt_global_enable(0);
    IfxAsclin_Asc_isrError(&uart0_handle);
}

IFX_INTERRUPT(uart1_er_isr, 0, UART1_ER_INT_PRIO)
{
    interrupt_global_enable(0);
    IfxAsclin_Asc_isrError(&uart1_handle);
}

IFX_INTERRUPT(uart2_er_isr, 0, UART2_ER_INT_PRIO)
{
    interrupt_global_enable(0);
    IfxAsclin_Asc_isrError(&uart2_handle);
}

IFX_INTERRUPT(uart3_er_isr, 0, UART3_ER_INT_PRIO)
{
    interrupt_global_enable(0);
    IfxAsclin_Asc_isrError(&uart3_handle);
}
