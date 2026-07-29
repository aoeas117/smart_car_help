/*********************************************************************************************************************

* TC264 Opensourec Library 即（TC264 开源库）是一个基于官方 SDK 接口的第三方开源库

* Copyright (c) 2022 SEEKFREE 逐飞科技

*

* 本文件是 TC264 开源库的一部分

*

* TC264 开源库 是免费软件

* 您可以根据自由软件基金会发布的 GPL（GNU General Public License，即 GNU通用公共许可证）的条款

* 即 GPL 的第3版（即 GPL3.0）或（您选择的）任何后来的版本，重新发布和/或修改它

*

* 本开源库的发布是希望它能发挥作用，但并未对其作任何的保证

* 甚至没有隐含的适销性或适合特定用途的保证

* 更多细节请参见 GPL

*

* 您应该在收到本开源库的同时收到一份 GPL 的副本

* 如果没有，请参阅<https://www.gnu.org/licenses/>

*/


#ifndef _isr_config_h
#define _isr_config_h


//======================================================特别注明====================================================
// 中断优先级不能设为相同值，相同中断优先级视为非法触发
//======================================================特别注明====================================================
//======================================================特别注明====================================================
// 中断优先级不能设为相同值，相同中断优先级视为非法触发
//======================================================特别注明====================================================
//======================================================特别注明====================================================
// 中断优先级不能设为相同值，相同中断优先级视为非法触发
//======================================================特别注明====================================================

// ISR_PRIORITY:    TC264总共255个中断优先级，范围 1-255，0优先级表示禁用此中断，255为最高优先级
// INT_SERVICE:     宏定义确定中断服务提供者，在TC264中，中断必须绑定服务，可选范围 IfxSrc_Tos_cpu0 / IfxSrc_Tos_cpu1 / IfxSrc_Tos_dma  不能同时设为其他值
// 如果将INT_SERVICE定义为IfxSrc_Tos_dma的话，ISR_PRIORITY的可选范围只有0-47！

//================================================PIT中断参数特别定义===============================================
#define CCU6_0_CH0_INT_SERVICE	IfxSrc_Tos_cpu0	    // 定义CCU6_0 PIT通道0中断服务类型，即中断由谁响应，可选 IfxSrc_Tos_cpu0 / IfxSrc_Tos_cpu1 / IfxSrc_Tos_dma  不能同时设为其他值
#define CCU6_0_CH0_ISR_PRIORITY 30	                // 定义CCU6_0 PIT通道0中断优先级，优先级范围1-255，越大优先级越高，和平常用的单片机一样

#define CCU6_0_CH1_INT_SERVICE	IfxSrc_Tos_cpu1	// 1kHz 传感器节拍 -> CPU1 (INS/EKF 独占核). 详见 isr.c 顶部说明
#define CCU6_0_CH1_ISR_PRIORITY 31

#define CCU6_1_CH0_INT_SERVICE	IfxSrc_Tos_cpu0
#define CCU6_1_CH0_ISR_PRIORITY 32

#define CCU6_1_CH1_INT_SERVICE	IfxSrc_Tos_cpu0
#define CCU6_1_CH1_ISR_PRIORITY 33



//================================================GPIO中断参数特别定义===============================================
// 通道0和通道4是共用一个中断函数，在中断内部通过标志位判断是谁触发的中断
#define EXTI_CH0_CH4_INT_SERVICE IfxSrc_Tos_cpu0	// 定义ERU通道0和通道4中断服务类型，即中断由谁响应，可选 IfxSrc_Tos_cpu0 / IfxSrc_Tos_cpu1 / IfxSrc_Tos_dma  不能同时设为其他值
#define EXTI_CH0_CH4_INT_PRIO  	40	                // 定义ERU通道0和通道4中断优先级，优先级范围1-255，越大优先级越高，和平常用的单片机一样

// 通道1和通道5是共用一个中断函数，在中断内部通过标志位判断是谁触发的中断
#define EXTI_CH1_CH5_INT_SERVICE IfxSrc_Tos_cpu0	// 定义ERU通道1和通道5中断服务类型，同上
#define EXTI_CH1_CH5_INT_PRIO  	41	                // 定义ERU通道1和通道5中断优先级，同上

// 通道2和通道6是共用一个中断函数，在中断内部通过标志位判断是谁触发的中断
#define EXTI_CH2_CH6_INT_SERVICE IfxSrc_Tos_dma	    // 定义ERU通道2和通道6中断服务类型，同上
#define EXTI_CH2_CH6_INT_PRIO  	5	                // 定义ERU通道2和通道6中断优先级，此处可选范围为0-47

// 通道3和通道7是共用一个中断函数，在中断内部通过标志位判断是谁触发的中断
#define EXTI_CH3_CH7_INT_SERVICE IfxSrc_Tos_cpu0	// 定义ERU通道3和通道7中断服务类型，同上
#define EXTI_CH3_CH7_INT_PRIO  	43	                // 定义ERU通道3和通道7中断优先级，同上


//===================================================DMA中断参数特别定义===============================================
#define	DMA_INT_SERVICE         IfxSrc_Tos_cpu0	    // ERU触发DMA中断服务类型，即中断由谁响应，可选 IfxSrc_Tos_cpu0 / IfxSrc_Tos_cpu1 / IfxSrc_Tos_dma  不能同时设为其他值
#define DMA_INT_PRIO  	        60	                // ERU触发DMA中断优先级，优先级范围1-255，越大优先级越高，和平常用的单片机一样


//===================================================串口中断参数特别定义===============================================
#define	UART0_INT_SERVICE       IfxSrc_Tos_cpu0	    // 定义串口0中断服务类型，即中断由谁响应，可选 IfxSrc_Tos_cpu0 / IfxSrc_Tos_cpu1 / IfxSrc_Tos_dma  不能同时设为其他值
#define UART0_TX_INT_PRIO       11	                // 定义串口0发送中断优先级，优先级范围1-255，越大优先级越高，和平常用的单片机一样
#define UART0_RX_INT_PRIO       10	                // 定义串口0接收中断优先级，优先级范围1-255，越大优先级越高，和平常用的单片机一样
#define UART0_ER_INT_PRIO       12	                // 定义串口0错误中断优先级，优先级范围1-255，越大优先级越高，和平常用的单片机一样

#define	UART1_INT_SERVICE       IfxSrc_Tos_cpu0
#define UART1_TX_INT_PRIO       13
#define UART1_RX_INT_PRIO       14
#define UART1_ER_INT_PRIO       15

#define	UART2_INT_SERVICE       IfxSrc_Tos_cpu0
#define UART2_TX_INT_PRIO       16
#define UART2_RX_INT_PRIO       17
#define UART2_ER_INT_PRIO       18

#define	UART3_INT_SERVICE       IfxSrc_Tos_cpu1	// GPS (T0009 UBX) -> CPU1, 与 EKF 同核. 详见 isr.c 顶部说明
#define UART3_TX_INT_PRIO       19
#define UART3_RX_INT_PRIO       20
#define UART3_ER_INT_PRIO       21


#endif
