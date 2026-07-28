#ifndef RCP_TYPE_H
#define RCP_TYPE_H

#ifdef __cplusplus
extern "C" {
#endif

#include "rcp_include.h"

/*************Tag ����**************/

// Tag ������
typedef void (*Tag_handler)(void*);
// �źŰ󶨴�����
typedef void (*Signal_handler)(void*);

// Tag �ṹ��
typedef struct Tag
{
	struct	Tag* node; // ָ����һ�� Tag �ڵ�
	char* name; // Tag ����
	Tag_handler parseTag_handler; // Tag ����������
	Tag_handler unparseTag_handler; // Tag ������������
} Tag;

/*********Category ����***********/

// Category ������
typedef int (*Category_handler)(cJSON*, void*, char*); // �����ļ�������

// Category �ṹ��
typedef struct Category
{
	struct Category* node;              // ָ����һ�� Category �ڵ�
	char* name;                         // Category ����
	Tag* TagHead;                       // parseTag ��ͷָ��
	Category_handler parse_handler;     // Category ����������
	Category_handler unparse_handler;   // Category ������������
	void* reliance;                     // ��������
} Category;

/********Category:data******************/

// Category:data ���ݳ�Ա
typedef struct Data_Member
{
	struct	Data_Member* node; // ��һ�����ݳ�Ա
	char* name; // ��������
	Tag* Tag; // ���ݶ�Ӧ�� Tag
	void* data; // ����ָ��
	unsigned short length; // ���ݳ���

} Data_Member;

// Category:data �� Tag ���ݽṹ
typedef struct Category_Data_Tag
{
	void* data_adress; // ���ݵ�ַ
	unsigned short length; // ���ݳ���
	cJSON* data_array; // ��������
} Category_Data_Tag;

/********Category:signal******************/

typedef struct Signal_Member
{
	struct Signal_Member* node; // ��һ���źų�Ա
	char* name; // �ź�����
	Tag* Tag; // �źŶ�Ӧ�� Tag
	void* data; // ����ָ��
	Signal_handler handler; // �źŴ�����
} Signal_Member;

typedef struct Category_Signal_Tag
{
	void* data_adress; // ���ݵ�ַ
	cJSON* stuff; // ��������
} Category_Signal_Tag;

/*************************************/

/***********rcp ��Ϣ*************/
typedef struct Receive_Message
{
	struct	Receive_Message* prev; // ��һ����Ϣ
	struct  Receive_Message* next; // ��һ����Ϣ
	unsigned short length; // ��Ϣ����
	unsigned char* data; // ��Ϣ����

} Receive_Message;

typedef enum frame_type // ֡����
{
	json_frame, // JSON ֡
	imu_frame, // IMU ֡
	gps_frame, // GPS ֡

} frame_type;

/*************uart_port*******************/
typedef struct UART_PORT_AD
{
	struct 
	{
		unsigned char *receive_buffer; // ���ջ�����ָ��
		unsigned short data_size; // ��Ч���ݳ���
		unsigned short offset; // ƫ����
		frame_type frame_t; // ֡����
	} receive;
	
	struct 
	{
		unsigned char *send_buffer; // ���ͻ�����ָ��
		unsigned char frame_head; // ֡ͷ
		unsigned short data_size; // ��Ч���ݳ���
	} send;

} UART_PORT_AD;

/************rcp ������************/

typedef void* (CJSON_CDECL* MALLOC_USER)(size_t sz); // �û��Զ��� malloc
typedef void (CJSON_CDECL* FREE_USER)(void* ptr); // �û��Զ��� free

typedef struct RCP_ADMINISTRATOR
{
	Category* CategoryGroup; // Category ��
	Receive_Message* ReceiveMessage; // ������Ϣ
	MALLOC_USER malloc_user;         // �û��Զ��� malloc ����
	FREE_USER	free_user;           // �û��Զ��� free ����
	UART_PORT_AD *uart_port_ad;      // UART �˿� 1
	UART_PORT_AD *uart_port_ad2;     // UART �˿� 2

} RCP_ADMINISTRATOR;

#ifdef __cplusplus
}
#endif

#endif 
