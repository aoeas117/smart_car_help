#ifndef RCP_USER_H
#define RCP_USER_H

#ifdef __cplusplus
extern "C" {
#endif


#include "rcp_include.h"



#define RCP_UART_IMFORMATION_OUTPUT 1 //串口信息输出（需重定向到printf）
#define RCP_MEMORY_STRATEGY 0 //内存使用策略（0：基础库 1：内存池 2：自定义）

#define UART_PORT 1 //串口方式

#if UART_PORT

#define UART_BUFFER_SIZE 256    //串口缓冲区大小
#define UART_FRAM_HEAD 0xFF     //串口帧头
#define FRAME_H_LENGTH 4        //帧头长度

/* rcp_task_handler() 单次调用最多处理几条消息。
 * 队列由 UART RX 中断无上限地生产, 消费侧必须排空 (否则堆只增不减),
 * 但也不能无限循环占住主循环 —— 遥测和参数下发和它在同一个循环里。 */
#define RCP_TASK_MAX_DRAIN 8

#endif
/************函数声明****************/



/************内存管理***************/
void* rcp_malloc    (size_t size);
void  rcp_free      (void* p);

#if(RCP_MEMORY_STRATEGY==2)
void rcp_set_memory_hook(MALLOC_USER malloc_user, FREE_USER free_user);//设置内存钩子
#endif

/**************************/

/*************初始化*****************/
RCP_RET rcp_init(void);
RCP_RET rcp_administrator_init(void);
/*************user function**************/
void rcp_unparse			(const char* CategoryName, const char* ObjectName);
void rcp_task_handler		(void);
void rcp_request_message    (const char* CategoryName,const char* ObjectName);
void rcp_unparse_highspeed  (const char* Message, unsigned short data_size);
/***********管理结构体*************/
extern RCP_ADMINISTRATOR* rcp_administrator;
/********************************/

#if UART_PORT
/**********uart_port**************/
void uart_port_init         (UART_PORT_AD* uart_port_ad);//初始化
void uart_receive_8bit      (UART_PORT_AD* uart_port_ad,unsigned char data8);//接收一个uint8数据
void uart_data_framepack    (UART_PORT_AD* uart_port_ad,unsigned char* data,unsigned short data_size,frame_type frame_t);//帧封装
/********************************/
#endif
#ifdef __cplusplus
}
#endif


#endif 

