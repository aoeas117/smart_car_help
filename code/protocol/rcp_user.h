#ifndef RCP_USER_H
#define RCP_USER_H

#ifdef __cplusplus
extern "C" {
#endif


#include "rcp_include.h"



#define RCP_UART_IMFORMATION_OUTPUT 1 // 调试信息输出重定向到printf
#define RCP_MEMORY_STRATEGY 0 // 内存使用策略 (0=静态内存 1=堆内存 2=远程内存)

#define UART_PORT 1 // 串口模式

#if UART_PORT

#define UART_BUFFER_SIZE 256    // 串口接收缓冲区大小
#define UART_FRAM_HEAD 0xFF     // 数据帧头
#define FRAME_H_LENGTH 4        // 帧头长度

#endif
/************用户配置****************/


/************内存接口***************/
void* rcp_malloc    (size_t size);
void  rcp_free      (void* p);

#if(RCP_MEMORY_STRATEGY==2)
void rcp_set_memory_hook(MALLOC_USER malloc_user, FREE_USER free_user); // 设置远程内存钩子
#endif

/**************************/

/*************初始化*****************/
RCP_RET rcp_init(void);
RCP_RET rcp_administrator_init(void);
/*************用户接口**************/
void rcp_unparse			(const char* CategoryName, const char* ObjectName);
void rcp_task_handler		(void);
void rcp_request_message    (const char* CategoryName,const char* ObjectName);
void rcp_unparse_highspeed  (const char* Message, unsigned short data_size);
/***********核心结构体*************/
extern RCP_ADMINISTRATOR* rcp_administrator;
/********************************/

#if UART_PORT
/**********串口接口**************/
void uart_port_init         (UART_PORT_AD* uart_port_ad); // 初始化串口
void uart_receive_8bit      (UART_PORT_AD* uart_port_ad,unsigned char data8); // 接收一个uint8数据
void uart_data_framepack    (UART_PORT_AD* uart_port_ad,unsigned char* data,unsigned short data_size,frame_type frame_t); // 帧封装
/********************************/
#endif
#ifdef __cplusplus
}
#endif


#endif
