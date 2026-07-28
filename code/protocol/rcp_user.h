#ifndef RCP_USER_H
#define RCP_USER_H

#ifdef __cplusplus
extern "C" {
#endif


#include "rcp_include.h"



#define RCP_UART_IMFORMATION_OUTPUT 1 //������Ϣ��������ض���printf��
#define RCP_MEMORY_STRATEGY 0 //�ڴ�ʹ�ò��ԣ�0�������� 1���ڴ�� 2���Զ��壩

#define UART_PORT 1 //���ڷ�ʽ

#if UART_PORT

#define UART_BUFFER_SIZE 256    //���ڻ�������С
#define UART_FRAM_HEAD 0xFF     //����֡ͷ
#define FRAME_H_LENGTH 4        //֡ͷ����

#endif
/************��������****************/



/************�ڴ����***************/
void* rcp_malloc    (size_t size);
void  rcp_free      (void* p);

#if(RCP_MEMORY_STRATEGY==2)
void rcp_set_memory_hook(MALLOC_USER malloc_user, FREE_USER free_user);//�����ڴ湳��
#endif

/**************************/

/*************��ʼ��*****************/
RCP_RET rcp_init(void);
RCP_RET rcp_administrator_init(void);
/*************user function**************/
void rcp_unparse			(const char* CategoryName, const char* ObjectName);
void rcp_task_handler		(void);
void rcp_request_message    (const char* CategoryName,const char* ObjectName);
void rcp_unparse_highspeed  (const char* Message, unsigned short data_size);
/***********����ṹ��*************/
extern RCP_ADMINISTRATOR* rcp_administrator;
/********************************/

#if UART_PORT
/**********uart_port**************/
void uart_port_init         (UART_PORT_AD* uart_port_ad);//��ʼ��
void uart_receive_8bit      (UART_PORT_AD* uart_port_ad,unsigned char data8);//����һ��uint8����
void uart_data_framepack    (UART_PORT_AD* uart_port_ad,unsigned char* data,unsigned short data_size,frame_type frame_t);//֡��װ
/********************************/
#endif
#ifdef __cplusplus
}
#endif


#endif 

