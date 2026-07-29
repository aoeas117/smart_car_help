#ifndef RCP_TYPE_H
#define RCP_TYPE_H

#ifdef __cplusplus
extern "C" {
#endif

#include "rcp_include.h"

/*************Tag 基础**************/

// Tag 处理函数
typedef void (*Tag_handler)(void*);
// 信号绑定处理函数
typedef void (*Signal_handler)(void*);

// Tag 结构体
typedef struct Tag
{
	struct	Tag* node; // 指向下一个 Tag 节点
	char* name; // Tag 名称
	Tag_handler parseTag_handler; // Tag 解析处理函数
	Tag_handler unparseTag_handler; // Tag 反解析处理函数
} Tag;

/*********Category 基础***********/

// Category 处理函数
typedef int (*Category_handler)(cJSON*, void*, char*); // 加载文件处理函数

// Category 结构体
typedef struct Category
{
	struct Category* node;              // 指向下一个 Category 节点
	char* name;                         // Category 名称
	Tag* TagHead;                       // parseTag 的头指针
	Category_handler parse_handler;     // Category 解析处理函数
	Category_handler unparse_handler;   // Category 反解析处理函数
	void* reliance;                     // 依赖数据
} Category;

/********Category:data******************/

// Category:data 数据成员
typedef struct Data_Member
{
	struct	Data_Member* node; // 下一个数据成员
	char* name; // 数据名称
	Tag* Tag; // 数据对应的 Tag
	void* data; // 数据指针
	unsigned short length; // 数据长度

} Data_Member;

// Category:data 的 Tag 数据结构
typedef struct Category_Data_Tag
{
	void* data_adress; // 数据地址
	unsigned short length; // 数据长度
	cJSON* data_array; // 数据数组
} Category_Data_Tag;

/********Category:signal******************/

typedef struct Signal_Member
{
	struct Signal_Member* node; // 下一个信号成员
	char* name; // 信号名称
	Tag* Tag; // 信号对应的 Tag
	void* data; // 数据指针
	Signal_handler handler; // 信号处理函数
} Signal_Member;

typedef struct Category_Signal_Tag
{
	void* data_adress; // 数据地址
	cJSON* stuff; // 其他数据
} Category_Signal_Tag;

/*************************************/

/***********rcp 消息*************/
typedef struct Receive_Message
{
	struct	Receive_Message* prev; // 上一个消息
	struct  Receive_Message* next; // 下一个消息
	unsigned short length; // 消息长度
	unsigned char* data; // 消息数据

} Receive_Message;

typedef enum frame_type // 帧类型
{
	json_frame, // JSON 帧
	imu_frame, // IMU 帧
	gps_frame, // GPS 帧

} frame_type;

/*************uart_port*******************/
typedef struct UART_PORT_AD
{
	struct 
	{
		unsigned char *receive_buffer; // 接收缓冲区指针
		unsigned short data_size; // 有效数据长度
		unsigned short offset; // 偏移量
		frame_type frame_t; // 帧类型
	} receive;
	
	struct 
	{
		unsigned char *send_buffer; // 发送缓冲区指针
		unsigned char frame_head; // 帧头
		unsigned short data_size; // 有效数据长度
	} send;

} UART_PORT_AD;

/************rcp 管理器************/

typedef void* (CJSON_CDECL* MALLOC_USER)(size_t sz); // 用户自定义 malloc
typedef void (CJSON_CDECL* FREE_USER)(void* ptr); // 用户自定义 free

typedef struct RCP_ADMINISTRATOR
{
	Category* CategoryGroup; // Category 组
	Receive_Message* ReceiveMessage; // 接收消息
	MALLOC_USER malloc_user;         // 用户自定义 malloc 函数
	FREE_USER	free_user;           // 用户自定义 free 函数
	UART_PORT_AD *uart_port_ad;      // UART 端口 1
	UART_PORT_AD *uart_port_ad2;     // UART 端口 2

} RCP_ADMINISTRATOR;

#ifdef __cplusplus
}
#endif

#endif 
