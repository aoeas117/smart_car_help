#include <rcp_Category.h>

/*
@brief 创建一个CategoryGroup
@param 无
@retval Category*: Category头指针
*/
Category* rcp_CategoryGroup_create(void)
{
	Category* head = (Category*)rcp_malloc(sizeof(Category));
	if (head == NULL)
	{
		#if (RCP_UART_IMFORMATION_OUTPUT)
				printf("error:%s----filename:%s----lineNum:%d", RCP_ERROR_NO_MEMORY, __FILE__, __LINE__);
		#endif

		return NULL;
	}

	head->TagHead = NULL;
	head->node = NULL;
	head->name = NULL;
	head->parse_handler = NULL;
	head->unparse_handler = NULL;
	head->reliance = NULL;

	return head;
}
/*
@brief 向CategoryGroup中添加一个Category
@param head: CategoryGroup头指针
@param name: Category名称
@param parse_handler: Category的解析处理函数
@param unparse_handler: Category的反解析处理函数
@retval 无
*/
void rcp_add_CategoryToGroup(Category *head,const char *name, Category_handler parse_handler, Category_handler unparse_handler)
{
	if (head == NULL || name == NULL)
	{
		#if (RCP_UART_IMFORMATION_OUTPUT)
			printf("error:%s----filename:%s----lineNum:%d", RCP_ERROR_INVALID_POINTER, __FILE__, __LINE__);
		#endif
		return;
	}

	if (rcp_get_specificCategory(head, name) != NULL) // 判断是否存在同名
	{
		#if (RCP_UART_IMFORMATION_OUTPUT)
			printf("error:%s----filename:%s----lineNum:%d", RCP_ERROR_SAME_NAME_CATEGORY, __FILE__, __LINE__);
		#endif
		return; // 不允许存在同名Category
	}
	Category* NextCategory= (Category*)rcp_malloc(sizeof(Category));
	if (NextCategory == NULL) // 内存不足
	{
		#if (RCP_UART_IMFORMATION_OUTPUT)
			printf("error:%s----filename:%s----lineNum:%d", RCP_ERROR_NO_MEMORY, __FILE__, __LINE__);
		#endif
		return;

	}

	NextCategory->TagHead = NULL;
	NextCategory->name = NULL;
	NextCategory->node = NULL;
	NextCategory->parse_handler = NULL;
	NextCategory->unparse_handler = NULL;
	NextCategory->reliance = NULL;


	Category* endCategory = rcp_get_endCategory(head);
	endCategory->node = NextCategory;
	endCategory->parse_handler = parse_handler;
	endCategory->unparse_handler = unparse_handler;
	endCategory->name= (char*)rcp_malloc(sizeof(char) * strlen(name) + 1);
	if (endCategory->name == NULL)
	{
		#if (RCP_UART_IMFORMATION_OUTPUT)
				printf("error:%s----filename:%s----lineNum:%d", RCP_ERROR_NO_MEMORY, __FILE__, __LINE__);
		#endif
		return;
	}


	memcpy(endCategory->name, name, sizeof(char) * strlen(name) + 1);

}


/**
* @brief 获取CategoryGroup尾节点
* @param head: CategoryGroup头指针
* @retval Category*: CategoryGroup尾节点
*/
Category* rcp_get_endCategory(Category* head)
{
	if (head == NULL)
	{
		#if (RCP_UART_IMFORMATION_OUTPUT)
			printf("error:%s----filename:%s----lineNum:%d", RCP_ERROR_INVALID_POINTER, __FILE__, __LINE__);
		#endif
		return NULL;
	}
	Category* endCategory = head;
	while (endCategory->node != NULL)
	{
		endCategory = endCategory->node;
	}
	return endCategory;

}

/*
@brief 获取指定Category节点
@param head: CategoryGroup头指针
@param name: Category名称
@retval Category*: 指定节点指针
*/
Category* rcp_get_specificCategory(Category* head, const char* name)
{
	if (head == NULL || name==NULL)
	{
		#if (RCP_UART_IMFORMATION_OUTPUT)
			printf("error:%s----filename:%s----lineNum:%d", RCP_ERROR_INVALID_POINTER, __FILE__, __LINE__);
		#endif
		return NULL;
	}
	Category* specificCategory = head;
	while (specificCategory->node != NULL)
	{
		if (strcmp(specificCategory->name, name) == 0)
			return specificCategory;
		else
			specificCategory = specificCategory->node;
	}
	return NULL;
}


/*
@brief 为Category设置reliance
@param head: CategoryGroup头指针
@param name: Category名称
@param reliance: 依赖数据结构指针
@retval 无
*/
void rcp_add_relianceToCategory(Category* head, const char* name, void* reliance)
{
	if (head == NULL || name == NULL)
	{
		#if (RCP_UART_IMFORMATION_OUTPUT)
			printf("error:%s----filename:%s----lineNum:%d", RCP_ERROR_INVALID_POINTER, __FILE__, __LINE__);
		#endif
		return;
	}
	Category* category = rcp_get_specificCategory(head, name);
	if (category == NULL)
	{
		#if (RCP_UART_IMFORMATION_OUTPUT)
				printf("error:%s----filename:%s----lineNum:%d", RCP_ERROR_NO_REGISTER_CATEGORY, __FILE__, __LINE__);
		#endif
		return;
	}
	category->reliance = reliance;
}




/*********Category: Data***************************/

/*
@brief 初始化Category_Data
@param head: CategoryGroup头指针
@retval 无
*/
void rcp_Category_Data_init(Category* head)
{
	rcp_add_CategoryToGroup(head, "data", rcp_Category_Data_ParseHandler, rcp_Category_Data_UnparseHandler);
	Category* Category_Data = rcp_get_specificCategory(head, "data");

	Category_Data->TagHead = rcp_TagGroup_create(); // 创建TagGroup
	// 注册Tag
	rcp_add_TagToGroup(Category_Data->TagHead, "double", rcp_Category_Data_ParseTag_double, rcp_Category_Data_UnparseTag_double);
	rcp_add_TagToGroup(Category_Data->TagHead, "float", rcp_Category_Data_ParseTag_float, rcp_Category_Data_UnparseTag_float);
	rcp_add_TagToGroup(Category_Data->TagHead, "int", rcp_Category_Data_ParseTag_int, rcp_Category_Data_UnparseTag_int);

	Category_Data->reliance = rcp_Category_Data_RelianceGroup_create(); // 创建Data_Member

}


/*
@brief 注册一个数据成员
@param name: 名称
@param TagName: Tag名
@param adress: 数据地址
@param length: 数据长度
@retval 无
*/
void rcp_Category_Data_Register_Data(const char* name, const char* TagName, void* Data_adrss, unsigned short length)
{
	Category* Category_Data = rcp_get_specificCategory(rcp_administrator->CategoryGroup, "data");
	rcp_Category_Data_add_DataMember((Data_Member*)Category_Data->reliance, name, TagName, Category_Data->TagHead, Data_adrss, length);
}

/*
@brief 向Category:Data TagGroup添加一个Tag
@param name: Tag名称
@param ParseHandler: Tag的解析处理函数
@param UnparseHandler: Tag的反解析处理函数
@retval 无
*/
void rcp_Category_Data_Register_Tag(const char* TagName, Tag_handler ParseHandler, Tag_handler UnparseHandler)
{
	Category* Category_Data = rcp_get_specificCategory(rcp_administrator->CategoryGroup, "data");
	rcp_add_TagToGroup(Category_Data->TagHead, TagName, ParseHandler, UnparseHandler);
}




// Handler

/*
@brief Category:Data的解析处理函数
@param load: JSON load对象
@param pram: Category依赖数据
@param name: 消息名
@retval 处理状态
*/
int rcp_Category_Data_ParseHandler(cJSON* load,void *pram,char* name)
{
	Data_Member* Data_head = (Data_Member*)pram;

	cJSON* data_name_json = cJSON_GetObjectItem(load, "name"); // 获取名称
	char* data_name = cJSON_GetStringValue(data_name_json);
	Data_Member* specific_Data = rcp_Category_Data_get_specificData(Data_head, data_name);
	if (specific_Data == NULL) return 0;

	cJSON* tag_name_json = cJSON_GetObjectItem(load, "tag");
	char* tag_name = cJSON_GetStringValue(tag_name_json);
	if (strcmp(tag_name, specific_Data->Tag->name)) return 0;

	cJSON* data_length_json = cJSON_GetObjectItem(load, "length");
	unsigned short data_length = cJSON_GetNumberValue(data_length_json);


	cJSON* Data_array = cJSON_GetObjectItem(load, "stuff");

	Category_Data_Tag Tag_Pram;

	Tag_Pram.data_adress = specific_Data->data;
	Tag_Pram.data_array = Data_array;
	Tag_Pram.length = data_length < specific_Data->length ? data_length : specific_Data->length;

	specific_Data->Tag->parseTag_handler(&Tag_Pram);

	return 1;


}
/*
@brief Category:Data的反解析处理函数
@param load: JSON load对象
@param pram: Category依赖数据
@param name: 消息名
@retval 处理状态
*/
int rcp_Category_Data_UnparseHandler(cJSON* load,void* pram,char* name)
{
	Data_Member* Data_head = (Data_Member*)pram;
	Data_Member* specific_Data = rcp_Category_Data_get_specificData(Data_head,name);

	cJSON* data_name_json = cJSON_CreateString(specific_Data->name);
	cJSON* tag_name_json = cJSON_CreateString(specific_Data->Tag->name);
	cJSON* data_length_json = cJSON_CreateNumber(specific_Data->length);
	cJSON* Data_array = cJSON_CreateArray();
	cJSON_AddItemToObject(load, "name", data_name_json);
	cJSON_AddItemToObject(load, "tag", tag_name_json);
	cJSON_AddItemToObject(load, "length", data_length_json);
	cJSON_AddItemToObject(load, "stuff", Data_array);

	Category_Data_Tag Tag_Pram;
	Tag_Pram.data_adress = specific_Data->data;
	Tag_Pram.data_array = Data_array;
	Tag_Pram.length = specific_Data->length;

	specific_Data->Tag->unparseTag_handler(&Tag_Pram);
	return 1;

}

// Reliance


/*
@brief 创建Data_Member
@param 无
@retval Data_Member: 头指针
*/
Data_Member* rcp_Category_Data_RelianceGroup_create(void)
{
	Data_Member* Data_head = (Data_Member*)rcp_malloc(sizeof(Data_Member));
	if (Data_head == NULL)
	{
		#if (RCP_UART_IMFORMATION_OUTPUT)
				printf("error:%s----filename:%s----lineNum:%d", RCP_ERROR_NO_MEMORY, __FILE__, __LINE__);
		#endif
		return NULL;
	}
	Data_head->data = NULL;
	Data_head->length = 0;
	Data_head->name = NULL;
	Data_head->node = NULL;
	Data_head->Tag = NULL;

	return Data_head;
}

/*
@brief 添加一个数据成员
@param DataHead: 数据成员头指针
@param name: 名称
@param TagName: Tag名
@param TagHead: TagGroup头指针
@param adress: 数据地址
@param length: 数据长度
@retval 无
*/
void rcp_Category_Data_add_DataMember(Data_Member* DataHead, const char* name, const char* TagName,Tag* TagHead, void* adress, unsigned short length)
{
	if (rcp_Category_Data_get_specificData(DataHead, name) != NULL) return;

	Data_Member* NextData= (Data_Member*)rcp_malloc(sizeof(Data_Member));
	NextData->data = NULL;
	NextData->length = 0;
	NextData->name = NULL;
	NextData->node = NULL;
	NextData->Tag = NULL;

	Data_Member* endData = rcp_Category_Data_get_endData(DataHead);
	endData->data = adress;
	endData->length = length;
	endData->name = (char*)rcp_malloc(sizeof(char) * strlen(name) + 1);
	endData->node = NextData;
	endData->Tag = rcp_get_specificTag(TagHead, TagName);

	memcpy(endData->name, name, sizeof(char) * strlen(name) + 1);


}
/*
@brief 获取数据成员尾指针
@param head: 数据成员头指针
@retval Data_Member*: 数据成员尾指针
*/
Data_Member* rcp_Category_Data_get_endData(Data_Member* head)
{
	Data_Member* endData = head;
	while (endData->node != NULL)
	{
		endData = endData->node;
	}
	return endData;
}


/*
@brief 获取指定名称的数据成员指针
@param head: 数据成员头指针
@param name: 数据成员名
@retval Data_Member*: 指定名称的数据成员指针
*/
Data_Member* rcp_Category_Data_get_specificData(Data_Member* head, const char* name)
{
	Data_Member* specificData = head;


	while (specificData->node != NULL)
	{

		if (strcmp(specificData->name, name) == 0)
			return specificData;
		else
			specificData = specificData->node;
	}
	return NULL;


}


/****************Category: Signal*******************************/


void rcp_Category_Signal_init(Category* head)
{
	rcp_add_CategoryToGroup(head, "signal", rcp_Category_Signal_ParseHandler, rcp_Category_Signal_UnparseHandler);
	Category* Category_Signal = rcp_get_specificCategory(head, "signal");

	Category_Signal->TagHead = rcp_TagGroup_create(); // 创建TagGroup
	// 注册Tag
	rcp_add_TagToGroup(Category_Signal->TagHead, "void", NULL, NULL);
	rcp_add_TagToGroup(Category_Signal->TagHead, "double", rcp_Category_Signal_ParseTag_double, rcp_Category_Signal_UnparseTag_double);


	Category_Signal->reliance = rcp_Category_Signal_RelianceGroup_create(); // 创建Signal_Member

}


/*
@brief 注册一个信号成员
@param name: 名称
@param TagName: Tag名
@param adress: 数据地址
@param handler: 信号回调
@retval 无
*/
void rcp_Category_Signal_Register_Signal(const char* name, const char* TagName, void* Data_adrss,Signal_handler handler)
{

	Category* Category_Signal = rcp_get_specificCategory(rcp_administrator->CategoryGroup, "signal"); // 获取signal_category信息
	rcp_Category_Signal_add_SignalMember((Signal_Member*)Category_Signal->reliance, name, TagName, Category_Signal->TagHead, handler,Data_adrss);

}

/*
@brief 向Category:Signal TagGroup添加一个Tag
@param name: Tag名称
@param ParseHandler: Tag的解析处理函数
@param UnparseHandler: Tag的反解析处理函数
@retval 无
*/
void rcp_Category_Signal_Register_Tag(const char* TagName, Tag_handler ParseHandler, Tag_handler UnparseHandler)
{
	Category* Category_Signal = rcp_get_specificCategory(rcp_administrator->CategoryGroup, "signal");
	rcp_add_TagToGroup(Category_Signal->TagHead, TagName, ParseHandler, UnparseHandler);
}


// Handler

/*
@brief Category:Signal的解析处理函数
@param load: JSON load对象
@param pram: Category依赖数据
@param name: 消息名
@retval 处理状态
*/
int rcp_Category_Signal_ParseHandler(cJSON* load, void* pram, char* name)
{
	Signal_Member* Signal_head = (Signal_Member*)pram;

	cJSON* signal_name_json = cJSON_GetObjectItem(load, "name"); // 获取信号名称
	char* signal_name = cJSON_GetStringValue(signal_name_json);
	Signal_Member* specific_Signal = rcp_Category_Signal_get_specificSignal(Signal_head, signal_name);
	if (specific_Signal == NULL) return 0; // 未注册信号

	cJSON* tag_name_json = cJSON_GetObjectItem(load, "tag");
	char* tag_name = cJSON_GetStringValue(tag_name_json);
	if (strcmp(tag_name, specific_Signal->Tag->name)) return 0; // tag名不匹配

	cJSON* Data = cJSON_GetObjectItem(load, "stuff"); // 获取数据

	if (!strcmp(tag_name, "void")) // void tag表示不携带数据
	{
		if(specific_Signal->handler != NULL)
			specific_Signal->handler(NULL);
		return 1;
	}

	Category_Signal_Tag Tag_Pram;
	Tag_Pram.data_adress = specific_Signal->data; // 数据地址
	Tag_Pram.stuff = Data; // 数据JSON对象

	if(specific_Signal->Tag->parseTag_handler!=NULL)
		specific_Signal->Tag->parseTag_handler(&Tag_Pram); // 解析数据

	if(specific_Signal->handler!=NULL)
		specific_Signal->handler(specific_Signal->data); // 触发回调

	return 1;


}
/**
 @brief Category_Signal的反解析处理函数
 @param load: load对象
 @param pram: Category依赖数据
 @param name: 消息名
 @retval 处理状态
*/
int rcp_Category_Signal_UnparseHandler(cJSON* load, void* pram, char* name)
{
	Signal_Member* Signal_head = (Signal_Member*)pram;
	Signal_Member* specific_Signal = rcp_Category_Signal_get_specificSignal(Signal_head, name);

	cJSON* signal_name_json = cJSON_CreateString(specific_Signal->name);
	cJSON* tag_name_json = cJSON_CreateString(specific_Signal->Tag->name);
	cJSON_AddItemToObject(load, "name", signal_name_json);
	cJSON_AddItemToObject(load, "tag", tag_name_json);

	if (strcmp(specific_Signal->Tag->name, "void")) // 如果tag为void则不需要序列化数据
	{
		cJSON* Data = cJSON_CreateObject();

		cJSON_AddItemToObject(load, "stuff", Data);

		Category_Signal_Tag Tag_Pram;
		Tag_Pram.data_adress = specific_Signal->data;
		Tag_Pram.stuff = Data;

		specific_Signal->Tag->unparseTag_handler(&Tag_Pram);

	}

	return 1;
}



/**
 @brief 创建Signal_Member
 @param NULL
 @retval Signal_Member: Signal_Member头指针
*/
Signal_Member* rcp_Category_Signal_RelianceGroup_create(void)
{

	Signal_Member* Signal_head = (Signal_Member*)rcp_malloc(sizeof(Signal_Member));
	Signal_head->handler = NULL;
	Signal_head->name = NULL;
	Signal_head->Tag = NULL;
	Signal_head->data = NULL;
	Signal_head->node = NULL;

	return Signal_head;
}


/**
 @brief 添加一个信号成员
 @param SignalHead: 信号成员头指针
 @param name: 信号名
 @param TagName: Tag名
 @param TagHead: TagGroup头指针
 @param handler: 信号回调
 @param data: 数据地址
 @retval 无
*/
void rcp_Category_Signal_add_SignalMember(Signal_Member* SignalHead, const char* name, const char* TagName,Tag* TagHead ,Signal_handler handler,void* data)
{

	if (rcp_Category_Signal_get_specificSignal(SignalHead, name) != NULL) return;
	Signal_Member* NextSignal = (Signal_Member*)rcp_malloc(sizeof(Signal_Member));
	NextSignal->name = NULL;
	NextSignal->node = NULL;
	NextSignal->Tag = NULL;
	NextSignal->handler = NULL;
	NextSignal->data = NULL;

	Signal_Member* endSignal = rcp_Category_Signal_get_endSignal(SignalHead);
	endSignal->name = (char*)rcp_malloc(sizeof(char) * strlen(name) + 1);
	endSignal->Tag = rcp_get_specificTag(TagHead, TagName);
	endSignal->handler = handler;
	endSignal->node=NextSignal;
	endSignal->data = data;

	memcpy(endSignal->name, name, sizeof(char) * strlen(name) + 1);


}

/*
@brief 获取信号成员尾指针
@param head: 信号成员头指针
@retval Data_Member*: 信号成员尾指针
*/
Signal_Member* rcp_Category_Signal_get_endSignal(Signal_Member* head)
{
	Signal_Member* endSignal = head;
	while (endSignal->node != NULL)
	{
		endSignal = endSignal->node;
	}
	return endSignal;
}





/*
@brief 获取指定名称的信号成员指针
@param head: 信号成员头指针
@param name: 信号成员名
@retval Data_Member*: 指定名称的信号成员指针
*/
Signal_Member* rcp_Category_Signal_get_specificSignal(Signal_Member* head, const char* name)
{
	Signal_Member* specificSignal = head;

	while (specificSignal->node != NULL)
	{

		if (strcmp(specificSignal->name, name) == 0)
			return specificSignal;
		else
			specificSignal = specificSignal->node;
	}
	return NULL;


}




/****************Category: Request*******************************/



/**
 @brief Category:Request的解析处理函数
 @param load: JSON load对象
 @param pram: Category依赖数据
 @param name: 消息名
 @retval 处理状态
*/
int rcp_Category_Request_ParseHandler(cJSON* load, void* pram, char* name)
{

	cJSON* Category_name_json = cJSON_GetObjectItem(load, "category");
	char* Category_name = cJSON_GetStringValue(Category_name_json); // 获取category名

	cJSON* object_name_json = cJSON_GetObjectItem(load, "name");
	char* object_name = cJSON_GetStringValue(object_name_json); // 获取object名

	rcp_unparse(Category_name,object_name);

	return 1;

}
/**
 @brief Category:Request的反解析处理函数
 @param load: JSON load对象
 @param pram: Category依赖数据
 @param name: 消息名
 @retval 处理状态
*/
int rcp_Category_Request_UnparseHandler(cJSON* load, void* pram, char* name)
{
	const char* Request_Category = (const char*)pram; // 需要请求的category名

	cJSON* Category_name_json = cJSON_CreateString(Request_Category);
	cJSON* object_name_json = cJSON_CreateString(name);
	cJSON_AddItemToObject(load, "category", Category_name_json);
	cJSON_AddItemToObject(load, "name", object_name_json);
	return 1;
}




/**
 @brief 初始化Category_Request
 @param head: CategoryGroup头指针
 @retval 无
*/
void rcp_Category_Request_init(Category* head)
{
	rcp_add_CategoryToGroup(head, "request", rcp_Category_Request_ParseHandler, rcp_Category_Request_UnparseHandler);

}




#if(RCP_UART_IMFORMATION_OUTPUT)


/*
@brief 通过串口打印所有注册Category名称，用于调试printf
@param 无
@retval 无
*/
void rcp_Query_Category(void)
{
	printf("\nCategory:");
	for (Category* P_Category = rcp_administrator->CategoryGroup; P_Category != NULL; P_Category = P_Category->node)
		if (P_Category->name != NULL)
			printf(" (%s) ", P_Category->name);
	printf("\n");
}


/*
@brief 通过串口Category:Data打印注册Tag名称，用于调试printf
@param 无
@retval 无
*/
void rcp_Category_Data_Query_Tag(void)
{
	printf("\nCategory:Data Tag:");
	for (Tag* P_Tag = rcp_administrator->CategoryGroup->TagHead; P_Tag != NULL; P_Tag = P_Tag->node)
		if (P_Tag->name != NULL)
			printf(" (%s) ", P_Tag->name);
	printf("\n");
}


/*
@brief 通过串口Category:Data打印注册DataMember，用于调试printf
@param 无
@retval 无
*/
void rcp_Category_Data_Query_Data(void)
{
	printf("\nCategory:Data DataMember:");
	for (Data_Member* P_Data = (Data_Member*)rcp_administrator->CategoryGroup->reliance; P_Data != NULL; P_Data = P_Data->node)
		if (P_Data->name != NULL)
			printf(" (%s:%s) ", P_Data->name, P_Data->Tag->name);
	printf("\n");
}




#endif
