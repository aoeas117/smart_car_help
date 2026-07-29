#ifndef RCP_TYPE_H
#define RCP_TYPE_H

#ifdef __cplusplus
extern "C" {
#endif

#include "rcp_include.h"

/*************Tag 锟斤拷锟斤拷**************/

// Tag 锟斤拷锟斤拷锟斤拷
typedef void (*Tag_handler)(void*);
// 锟脚号绑定达拷锟斤拷锟斤拷
typedef void (*Signal_handler)(void*);

// Tag 锟结构锟斤拷
typedef struct Tag
{
	struct	Tag* node; // 指锟斤拷锟斤拷一锟斤拷 Tag 锟节碉拷
	char* name; // Tag 锟斤拷锟斤拷
	Tag_handler parseTag_handler; // Tag 锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷
	Tag_handler unparseTag_handler; // Tag 锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷
} Tag;

/*********Category 锟斤拷锟斤拷***********/

// Category 锟斤拷锟斤拷锟斤拷
typedef int (*Category_handler)(cJSON*, void*, char*); // 锟斤拷锟斤拷锟侥硷拷锟斤拷锟斤拷锟斤拷

// Category 锟结构锟斤拷
typedef struct Category
{
	struct Category* node;              // 指锟斤拷锟斤拷一锟斤拷 Category 锟节碉拷
	char* name;                         // Category 锟斤拷锟斤拷
	Tag* TagHead;                       // parseTag 锟斤拷头指锟斤拷
	Category_handler parse_handler;     // Category 锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷
	Category_handler unparse_handler;   // Category 锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷
	void* reliance;                     // 锟斤拷锟斤拷锟斤拷锟斤拷
} Category;

/********Category:data******************/

// Category:data 锟斤拷锟捷筹拷员
typedef struct Data_Member
{
	struct	Data_Member* node; // 锟斤拷一锟斤拷锟斤拷锟捷筹拷员
	char* name; // 锟斤拷锟斤拷锟斤拷锟斤拷
	Tag* Tag; // 锟斤拷锟捷讹拷应锟斤拷 Tag
	void* data; // 锟斤拷锟斤拷指锟斤拷
	unsigned short length; // 锟斤拷锟捷筹拷锟斤拷

} Data_Member;

// Category:data 锟斤拷 Tag 锟斤拷锟捷结构
typedef struct Category_Data_Tag
{
	void* data_adress; // 锟斤拷锟捷碉拷址
	unsigned short length; // 锟斤拷锟捷筹拷锟斤拷
	cJSON* data_array; // 锟斤拷锟斤拷锟斤拷锟斤拷
} Category_Data_Tag;

/********Category:signal******************/

typedef struct Signal_Member
{
	struct Signal_Member* node; // 锟斤拷一锟斤拷锟脚号筹拷员
	char* name; // 锟脚猴拷锟斤拷锟斤拷
	Tag* Tag; // 锟脚号讹拷应锟斤拷 Tag
	void* data; // 锟斤拷锟斤拷指锟斤拷
	Signal_handler handler; // 锟脚号达拷锟斤拷锟斤拷
} Signal_Member;

typedef struct Category_Signal_Tag
{
	void* data_adress; // 锟斤拷锟捷碉拷址
	cJSON* stuff; // 锟斤拷锟斤拷锟斤拷锟斤拷
} Category_Signal_Tag;

/*************************************/

/***********rcp 锟斤拷息*************/
typedef struct Receive_Message
{
	struct	Receive_Message* prev; // 锟斤拷一锟斤拷锟斤拷息
	struct  Receive_Message* next; // 锟斤拷一锟斤拷锟斤拷息
	unsigned short length; // 锟斤拷息锟斤拷锟斤拷
	unsigned char* data; // 锟斤拷息锟斤拷锟斤拷

} Receive_Message;

typedef enum frame_type // 帧锟斤拷锟斤拷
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
		unsigned char *receive_buffer; // 锟斤拷锟秸伙拷锟斤拷锟斤拷指锟斤拷
		unsigned short data_size; // 锟斤拷效锟斤拷锟捷筹拷锟斤拷
		unsigned short offset; // 偏锟斤拷锟斤拷
		frame_type frame_t; // 帧锟斤拷锟斤拷
	} receive;
	
	struct 
	{
		unsigned char *send_buffer; // 锟斤拷锟酵伙拷锟斤拷锟斤拷指锟斤拷
		unsigned char frame_head; // 帧头
		unsigned short data_size; // 锟斤拷效锟斤拷锟捷筹拷锟斤拷
	} send;

} UART_PORT_AD;

/************rcp 锟斤拷锟斤拷锟斤拷************/

typedef void* (CJSON_CDECL* MALLOC_USER)(size_t sz); // 锟矫伙拷锟皆讹拷锟斤拷 malloc
typedef void (CJSON_CDECL* FREE_USER)(void* ptr); // 锟矫伙拷锟皆讹拷锟斤拷 free

typedef struct RCP_ADMINISTRATOR
{
	Category* CategoryGroup; // Category 锟斤拷
	Receive_Message* ReceiveMessage; // 锟斤拷锟斤拷锟斤拷息
	MALLOC_USER malloc_user;         // 锟矫伙拷锟皆讹拷锟斤拷 malloc 锟斤拷锟斤拷
	FREE_USER	free_user;           // 锟矫伙拷锟皆讹拷锟斤拷 free 锟斤拷锟斤拷
	UART_PORT_AD *uart_port_ad;      // UART 锟剿匡拷 1
	UART_PORT_AD *uart_port_ad2;     // UART 锟剿匡拷 2

} RCP_ADMINISTRATOR;

#ifdef __cplusplus
}
#endif

#endif 
