#include "ano_receive.h"
#include "rcp_user.h"
RCP_ADMINISTRATOR* rcp_administrator;
#include "zf_driver_uart.h"
/************内存管理***************/
/*
* @brief 分配内存空间（支持自定义）
* @param size 分配空间大小
* @retval void* 分配空间首地址
*/
void* rcp_malloc(size_t size)
{
	#if(RCP_MEMORY_STRATEGY==0)
		return	malloc(size);
	#elif(RCP_MEMORY_STRATEGY==1)
		return	MP_malloc(size);
	#elif
		return rcp_administrator->malloc_user(size);
    #else
		return NULL;
	#endif
}

/*
*@brief 释放rcp_malloc分配的空间
*@param p 被分配空间的首地址（需由rcp_malloc返回）
*/
void rcp_free(void* p)
{

	#if(RCP_MEMORY_STRATEGY==0)
		free(p);
	#elif(RCP_MEMORY_STRATEGY==1)
		MP_free(p);
	#elif(RCP_MEMORY_STRATEGY==2)
		rcp_administrator->free_user(p);
    #else
		return;
	#endif

}


#if(RCP_MEMORY_STRATEGY==2)

void rcp_set_memory_hook(MALLOC_USER malloc_user,FREE_USER free_user)//设置内存钩子
{
	rcp_administrator->malloc_user = malloc_user;
	rcp_administrator->free_user = free_user;

}

#endif


/**************rcp 初始化****************/
RCP_RET rcp_init(void)
{
	RCP_RET ret=rcp_success;
	//内存池初始化
	#if(RCP_MEMORY_STRATEGY==1)
	ret=MP_init();
	#endif
	//管理结构体初始化
	ret=rcp_administrator_init();

	return ret;
}



/*
 *brief rcp管理结构体初始化
 *param 无
 *retval 无
 */

RCP_RET rcp_administrator_init(void)
{
	RCP_RET ret=rcp_success;
	rcp_administrator = (RCP_ADMINISTRATOR*)rcp_malloc(sizeof(RCP_ADMINISTRATOR));//分配空间

	rcp_administrator->CategoryGroup = rcp_CategoryGroup_create();
	rcp_administrator->ReceiveMessage = rcp_MessageQueue_Create();
	#if UART_PORT
	rcp_administrator->uart_port_ad= (UART_PORT_AD*)rcp_malloc(sizeof(UART_PORT_AD));
	rcp_administrator->uart_port_ad2= (UART_PORT_AD*)rcp_malloc(sizeof(UART_PORT_AD));
	uart_port_init(rcp_administrator->uart_port_ad);
	uart_port_init(rcp_administrator->uart_port_ad2);

	#endif

	if (rcp_administrator->CategoryGroup==NULL|| rcp_administrator->ReceiveMessage==NULL || rcp_administrator == NULL)
	{
		#if (RCP_UART_IMFORMATION_OUTPUT)
				printf("error:%s----filename:%s----lineNum:%d", RCP_ERROR_NO_MEMORY, __FILE__, __LINE__);
		#endif  

		ret=rcp_fail;
		return ret;
	}

	rcp_Category_Data_init(rcp_administrator->CategoryGroup);       //Category：Data初始化
	rcp_Category_Signal_init(rcp_administrator->CategoryGroup);     //Category：Signal初始化
	rcp_Category_Request_init(rcp_administrator->CategoryGroup);    //Category：Request初始化

	return ret;

}
/**************************************/
/**********rcp task handler************/


/**
*@brief 解析JSON
*@param Message:消息首指针
*@retval 无
*/
static void rcp_parse(char *Message)
{
	
	cJSON* Message_JSON = cJSON_Parse(Message);
	cJSON* Category_JSON = cJSON_GetObjectItem(Message_JSON, "category");//解析Category名
	char* Category_str = cJSON_GetStringValue(Category_JSON);

	Category* SpecificCategory= rcp_get_specificCategory(rcp_administrator->CategoryGroup, Category_str);
	if (SpecificCategory == NULL)
	{
		cJSON_Delete(Message_JSON);//删除JSON对象（释放空间）
		return;
	}
	cJSON* load = cJSON_GetObjectItem(Message_JSON, "load");//获取负载

	SpecificCategory->parse_handler(load,SpecificCategory->reliance,NULL);//Category解析
	
	cJSON_Delete(Message_JSON);//删除JSON对象（释放空间）

}


/**
*@brief 将Object转化为JSON格式
*@param CategoryName:对应Object的Categoryname
*@param ObjectName:Objectname
*@retval 无
*/
void rcp_unparse(const char* CategoryName,const char* ObjectName)
{
	cJSON* Message_JSON = cJSON_CreateObject();

	Category* SpecificCategory = rcp_get_specificCategory(rcp_administrator->CategoryGroup, CategoryName);

	if (SpecificCategory == NULL)
	{
		cJSON_Delete(Message_JSON);
		#if (RCP_UART_IMFORMATION_OUTPUT)
			printf("error:%s----filename:%s----lineNum:%d", RCP_ERROR_NO_REGISTER_CATEGORY, __FILE__, __LINE__);
		#endif
		return;
	}
	cJSON* load = cJSON_CreateObject();
	cJSON_AddItemToObject(Message_JSON, "category", cJSON_CreateString(SpecificCategory->name));
	cJSON_AddItemToObject(Message_JSON, "load", load);

	SpecificCategory->unparse_handler(load, SpecificCategory->reliance,(char*)ObjectName);

	char* Message = cJSON_Print(Message_JSON);
	/********帧封装*********/
	uart_data_framepack(rcp_administrator->uart_port_ad,(unsigned char*)Message,strlen(Message)+1,json_frame);//json帧封装

	//printf("%s", Message);
	//rcp_Receive_Message(Message, strlen(Message) + 1);

	/*****************/
	free(Message);
	cJSON_Delete(Message_JSON);

	
}

/**
 * @brief 高速消息发送
 * @param Message:外部消息
 * @retval 无
 */
void rcp_unparse_highspeed(const char* Message, unsigned short data_size)
{
    uart_data_framepack(rcp_administrator->uart_port_ad,(unsigned char*)Message,data_size,imu_frame);//高速帧封装
}



/**
*@brief 请求消息
*@param CategoryName:对应Object的Categoryname
*@param ObjectName:Objectname
*@retval 无
*/
void rcp_request_message(const char* CategoryName,const char* ObjectName)
{
	Category* SpecificCategory = rcp_get_specificCategory(rcp_administrator->CategoryGroup, "request");//获取request_category
	SpecificCategory->reliance = (void*)CategoryName;
	rcp_unparse("request",ObjectName);
	
}





/*
*@brief 核心任务
*@param 无
*@retval 无
*/
void rcp_task_handler(void)//rcp任务处理
{
	/* 必须把队列 *排空*, 不能每次只取一条。
	 *
	 * 生产者 rcp_Receive_Message() 跑在 UART2 RX 中断里, 每收到一帧就
	 * rcp_malloc 一个节点 + 一份载荷拷贝, 队列本身没有深度上限。
	 * 原来这里是 if 而不是 while, 消费速率 = 主循环调用频率 (1 条/次);
	 * 上位机发得比这个快, 堆就只增不减, 最终 malloc 返回 NULL ——
	 * 而这条链路上没有一处检查 rcp_malloc 的返回值, 表现是跑一段时间后跑飞。
	 *
	 * RCP_TASK_MAX_DRAIN 是硬上界: 万一中断持续灌数据, 也不能让这个循环
	 * 无限期占住主循环 (遥测和 PID 下发都在同一个循环里)。剩下的下次再取。 */
	unsigned int drained = 0;

	while (drained < RCP_TASK_MAX_DRAIN
	       && rcp_MessageQueue_hasMessage(rcp_administrator->ReceiveMessage))//如果消息队列存在消息
	{
		Receive_Message* Message = rcp_take_Message();//取出一条消息
		if (Message == NULL) break;
		rcp_parse((char*)Message->data);//解析该消息
		rcp_delete_Message(Message);//释放消息占用的空间
		drained++;
	}
}


#if UART_PORT

/**********uart_port***********/

/** 
*@brief 串口帧管理器初始化
*@param uart_port_ad 串口帧管理器指针
*@retval 无
*/
void uart_port_init(UART_PORT_AD* uart_port_ad)
{
	uart_port_ad->receive.data_size=0;
	uart_port_ad->receive.offset=0;
	uart_port_ad->receive.receive_buffer=(unsigned char*)rcp_malloc(UART_BUFFER_SIZE*sizeof(unsigned char));

	uart_port_ad->send.data_size=0;
	uart_port_ad->send.frame_head=UART_FRAM_HEAD;
	uart_port_ad->send.send_buffer=(unsigned char*)rcp_malloc(UART_BUFFER_SIZE*sizeof(unsigned char));

	uart_port_ad->send.send_buffer[0]=uart_port_ad->send.frame_head;
}



/** 
*@brief 接收一个串口数据
*@param uart_port_ad 串口帧管理器指针
*@param data8 串口数据的拷贝
*@retval 无
*/
void uart_receive_8bit(UART_PORT_AD* uart_port_ad,unsigned char data8)
{
    if(uart_port_ad->receive.offset==0)//如果接收缓存为空，此时每接收一个数据就要判断帧头
    {
        if(data8==uart_port_ad->send.frame_head)//如果是帧头
            uart_port_ad->receive.receive_buffer[uart_port_ad->receive.offset++]=data8;

    }else//如果接收缓存不为空，此时要接收所有数据
    {
        uart_port_ad->receive.receive_buffer[uart_port_ad->receive.offset++]=data8;
        if(uart_port_ad->receive.offset==3)
        {
            uart_port_ad->receive.data_size=(uart_port_ad->receive.receive_buffer[1]<<8)|uart_port_ad->receive.receive_buffer[2];//获取数据长度
            if(uart_port_ad->receive.data_size > UART_BUFFER_SIZE-FRAME_H_LENGTH)//帧长度过长，buffer不足
            {
                uart_port_ad->receive.offset=0;
                uart_port_ad->receive.data_size=0;//重新接收
            }
        }

        if(uart_port_ad->receive.data_size&&(uart_port_ad->receive.data_size==uart_port_ad->receive.offset-FRAME_H_LENGTH))//透明数据接收完毕
        {

            if(uart_port_ad->receive.receive_buffer[3]==json_frame)
            {
                rcp_Receive_Message(uart_port_ad->receive.receive_buffer+FRAME_H_LENGTH, uart_port_ad->receive.data_size);//接收一条消息
            }
            else if(uart_port_ad->receive.receive_buffer[3]==imu_frame)
            {
                /* 长度按 uint16 传, 不要截成 int8_t —— 那会让 >=128 字节的
                 * ANO 帧全部被 ano_check() 当成"未收全"丢掉。 */
                ano_unprase(uart_port_ad->receive.receive_buffer+FRAME_H_LENGTH, uart_port_ad->receive.data_size);
            }

            uart_port_ad->receive.offset=0;
            uart_port_ad->receive.data_size=0;
        }

        else if(uart_port_ad->receive.offset-FRAME_H_LENGTH > uart_port_ad->receive.data_size)//透明数据接收长度大于帧描述长度
        {
            uart_port_ad->receive.offset=0;
            uart_port_ad->receive.data_size=0;//重新接收
        }

    }

}

/** 
*@brief 帧封装
*@param uart_port_ad 串口帧管理器指针
*@param data 数据负载的地址
*@param data_size 数据大小
*@retval 无
*/
void uart_data_framepack(UART_PORT_AD* uart_port_ad,unsigned char* data,unsigned short data_size,frame_type frame_t)//帧封装
{
	if(data_size+3>UART_BUFFER_SIZE) return;	uart_port_ad->send.send_buffer[0]= UART_FRAM_HEAD;
	uart_port_ad->send.send_buffer[1]=data_size>>8;//数据长度
	uart_port_ad->send.send_buffer[2]=data_size&0xff;
	uart_port_ad->send.send_buffer[3]=frame_t;//帧类型

	memcpy(uart_port_ad->send.send_buffer+FRAME_H_LENGTH,data,data_size);
    uart_write_buffer(UART_2, uart_port_ad->send.send_buffer,data_size+FRAME_H_LENGTH);
}
#endif





/******************************/
