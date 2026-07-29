#ifndef RCP_ERROR
#define RCP_ERROR

#ifdef __cplusplus
extern "C" {
#endif

typedef enum
{
    rcp_fail=0,
    rcp_success=1,
}RCP_RET;


#define RCP_ERROR_NO_MEMORY "no_memory"//内存不足
#define RCP_ERROR_NO_REGISTER_CATEGORY "no_register_category"//未注册category
#define RCP_ERROR_SAME_NAME_CATEGORY "the_same_name_category"//同名category
#define RCP_ERROR_INVALID_POINTER "invalid_pointer"//无效指针
		
	



#ifdef __cplusplus
}
#endif





#endif
