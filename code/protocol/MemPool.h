#ifndef __MEMPOOL_H
#define __MEMPOOL_H
#include "MemPoolDef.h"

#ifdef __cplusplus
extern "C" {
#endif



typedef struct BLOCK // 块
{
	struct BLOCK* pBlockNext; /* 下一个块 */
}BlockTypedef;

typedef struct BLOCKSTACK
{
	BlockTypedef* pTop;    /* 栈顶 */
	BlockTypedef* pBottom; /* 栈底 */
}BlockStackTypedef; // 块管理栈

typedef struct AREA // 区
{
	MP_uintx_t Total_Count;	      /* 区域: 可存储块总数 */
	MP_uintx_t Used_Count;	      /* 区域: 已使用的存储块数 */
	MP_uintx_t Block_Size;	      /* 区域: 存储块大小(常量) */
	MP_uintx_t Addr_Base;		      /* 区域基地址 */
	BlockStackTypedef* pBlockStack; /* 块管理栈 */
}AreaTypedef;

typedef struct AREALIST // 区域链表
{
	AreaTypedef* pArea;			   /* 区 */
	struct AREALIST* pAreaNext;	   /* 下一个区 */
}AreaListTypedef;

typedef struct MEMPOOLT // 内存池
{
	MP_uintx_t ID;				/* 池ID */
	MP_uintx_t Pool_Size;		/* 池总大小 */
	MP_uintx_t Addr_Base;		/* 内核内存池基地址 */
	MP_uintx_t PoolSys_Size;	/* 内存池内核系统占用大小 */
	MP_uintx_t Used_Size;		/* 池已使用的内存大小 */
	AreaListTypedef* pAreaList;	/* 区域链表 */
}MemPoolTypedef;

typedef struct KMALLOC // 内核内存占用管理结构
{
	MP_uintx_t* pAddr;   // 内核占用的地址 (初始化地址，之后将栈顶地址开始)
	MP_uintx_t Size;     // 内核占用大小 (初始化大小)
	MP_uintx_t Used_Count; // 已使用占用 (初始化为0)
}KMALLOCTypedef;

extern MemPoolTypedef MP; // MP存储内存池信息，作为内存池的控制器；默认不存储内存池信息中的地址信息，防止用户通过地址修改内存池数据；可在MemPoolDef.h文件中通过修改宏来显示地址

/*Mem Pool API----------------------------------------------------------BEGIN*/

MP_STATE MP_setMemPool(MP_uintx_t AddrTop, MP_uintx_t PoolSize); // 设置内存池
MP_STATE MP_addArea(MP_uintx_t BlockSize, MP_uintx_t TotalCount); // 添加内存池区域
MP_STATE MP_initMemPool(void); // 初始化内存池
void* MP_malloc(MP_uintx_t size); // 从内存池分配内存
MP_STATE MP_free(void* Addr); // 释放内存池中内存
void* MP_Kmalloc(KMALLOCTypedef* Continuous, MP_uintx_t size); // 内核内存占用分配
unsigned int MP_readAreaNumber(void); // 读取区域数量
AreaTypedef MP_readAreaMsg(unsigned int num); // 读取指定区域信息 (从栈顶地址开始地址起始为0)
unsigned int MP_readBlockNumber(void); // 读取块数量
MP_STATE MP_init(void); // 内存池初始化
/*Mem Pool API----------------------------------------------------------END*/





#ifdef __cplusplus
}
#endif




#endif // !__MEMPOOL_H
