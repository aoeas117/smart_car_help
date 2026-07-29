#include <MemPool.h>
#include <stdio.h>
static MemPoolTypedef *MemPool;
MemPoolTypedef MP; // MP存储内存池信息，作为内存池的控制器，默认不存储内存池信息中的地址信息，防止用户通过地址修改内存池数据。可在MemPoolDef.h文件中通过修改宏来显示地址

/*static--------------------------------------------------BEGIN*/
static MP_uintx_t MP_readPoolSysSize(MemPoolTypedef* pMemPool); // 读取内存池系统大小
static MP_uintx_t MP_readPoolBlockSize(MemPoolTypedef* pMemPool); // 读取内存池块总大小
static AreaListTypedef* MP_createAreaList(void); // 创建区域链表
static MP_uintx_t MP_readAreaCount(AreaListTypedef*); // 读取区域数量
static MP_STATE MP_pushAreaList(AreaListTypedef*, MP_uintx_t, MP_uintx_t); // 在区域链表中添加一个新区域节点
static MP_STATE MP_initBlockStack(MemPoolTypedef* pMemPool); // 初始化块栈
static MP_STATE MP_copyMemPoolToMP(MemPoolTypedef* pMemPool, MemPoolTypedef* MP); // 复制pMemPool到MP
static MP_STATE MP_pushBlockStack(BlockStackTypedef* pBlockStack, MP_uintx_t Addr, MP_uintx_t key); // 压入栈
static char MP_emptyBlockStack(BlockStackTypedef* pBlockStack); // 判断块栈是否为空
static void* MP_popBlockStack(BlockStackTypedef* pBlockStack, MP_uintx_t lock); // 弹出栈
static void MP_sortAreaList(AreaListTypedef* pNode); // 区域排序
/*static--------------------------------------------------END*/

/**
  * @brief  设置内存池，__MEMPOOL_MODE = 3时，PoolSize和AddrBase均无效，模式检查即可
  * @param  AddrTop		内存池顶部地址
  * @param	PoolSize	内存池大小
  * @retval MP_STATE	内存池状态
  */
MP_STATE MP_setMemPool(MP_uintx_t AddrBase, MP_uintx_t PoolSize)
{
#if (__MEMPOOL_MODE == 3)
	if (MemPool == MP_NULL) {
		MemPool = (MemPoolTypedef*)malloc(sizeof(MemPoolTypedef));
		if (MemPool == MP_NULL)return MP_ERR;
	}
	MemPool->Addr_Base = (MP_uintx_t)MP_NULL;
	MemPool->PoolSys_Size = 0;
	MemPool->Pool_Size = 0;
	MemPool->Used_Size = 0;
	MemPool->pAreaList = MP_NULL;
	MemPool->ID = 1;
#endif
	return MP_OK;
}

/**
  * @brief  添加内存池区域
  * @param  BlockSize	块大小(4字节对齐)
  * @param	TotalCount	块总数量
  * @retval MP_STATE	内存池状态
  */
MP_STATE MP_addArea(MP_uintx_t BlockSize, MP_uintx_t TotalCount)
{
	if (BlockSize <= 0 || TotalCount <= 0)return MP_ERR;
	if ((BlockSize % 4) != 0)BlockSize = BlockSize + (4 - (BlockSize % 4));
#if (__MEMPOOL_MODE == 3)
	if (MemPool->pAreaList == MP_NULL) {
		MemPool->pAreaList = MP_createAreaList();
		if (MemPool->pAreaList == MP_NULL)return MP_ERR;
	}
	if (MP_pushAreaList(MemPool->pAreaList, BlockSize, TotalCount) == MP_ERR)return MP_ERR;
#endif
	return MP_OK;
}

/**
  * @brief  初始化内存池
  * @param  无
  * @retval MP_STATE	内存池状态
  */
MP_STATE MP_initMemPool(void)
{
	MP_uintx_t BlockTotalSize = 0; // 块总数量所占内存大小
	MP_uintx_t BlockTotalCount = 0;
#if (__MEMPOOL_MODE == 3)
	MemPool->PoolSys_Size = MP_readPoolSysSize(MemPool);
	BlockTotalSize = MP_readPoolBlockSize(MemPool);
	MemPool->Pool_Size = MemPool->PoolSys_Size + BlockTotalSize;
	if (BlockTotalSize <= 0) {
		free(MemPool);
		return MP_ERR;
	}
	if (MemPool->pAreaList != MP_NULL) {
		for (AreaListTypedef* Area = MemPool->pAreaList->pAreaNext; Area != NULL; Area = Area->pAreaNext) {
			BlockTotalCount += Area->pArea->Total_Count;
		}
	}
	MemPool->Used_Size = MemPool->PoolSys_Size;
	/*分配内存池*/
	MemPool->Addr_Base = (MP_uintx_t)malloc((BlockTotalSize+ (sizeof(BlockTypedef) * BlockTotalCount)));
#endif
	MP_sortAreaList(MemPool->pAreaList);
	if (MP_initBlockStack(MemPool) == MP_ERR)return MP_ERR;
	MP_copyMemPoolToMP(MemPool, &MP);
	return MP_OK;
}

/**
  * @brief  复制pMemPool到MP
  * @param  pMemPool
  * @param  MP
  * @retval 内存池状态
  */
static MP_STATE MP_copyMemPoolToMP(MemPoolTypedef* pMemPool, MemPoolTypedef* MP)
{
	if (pMemPool == MP_NULL)return MP_ERR;
	if (MP == MP_NULL)return MP_ERR;
	MP->ID = pMemPool->ID;
	MP->Pool_Size = pMemPool->Pool_Size;
#if __MP_SHOW_ADDR
	MP->Addr_Base = pMemPool->Addr_Base;
	MP->pAreaList = pMemPool->pAreaList;
#else
	MP->Addr_Base = (MP_uintx_t)MP_NULL;
	MP->pAreaList = MP_NULL;
#endif
	MP->PoolSys_Size = pMemPool->PoolSys_Size;
	MP->Used_Size = pMemPool->Used_Size;

	return MP_OK;
}

/**
  * @brief  读取内存池系统大小
  * @param  pMemPool	内存池控制器地址
  * @retval 内存池系统大小
  */
static MP_uintx_t MP_readPoolSysSize(MemPoolTypedef* pMemPool)
{
	MP_uintx_t PoolSYS_Size = 0; // 内核系统大小
	MP_uintx_t AreaCount = 0; // 区域数量
	MP_uintx_t BlockTotalCount = 0; // 所有块总数量
	MP_uintx_t BlockTotalSize = 0; // 块总数量所占内存大小
	AreaCount = MP_readAreaCount(pMemPool->pAreaList); // 区域数量
	if (pMemPool->pAreaList != MP_NULL) {
		for (AreaListTypedef* Area = pMemPool->pAreaList->pAreaNext; Area != NULL; Area = Area->pAreaNext) {
			BlockTotalCount += Area->pArea->Total_Count;
			BlockTotalSize += Area->pArea->Total_Count * Area->pArea->Block_Size;
		}
	}
	/*计算所有内核系统大小*/
	PoolSYS_Size = sizeof(MemPoolTypedef) + // 内存池结构大小
		sizeof(AreaListTypedef) * (AreaCount + 1) + // 区域链表结构大小
		sizeof(AreaTypedef) * AreaCount + // 区域结构大小
		sizeof(BlockStackTypedef) * AreaCount + // 块管理栈大小
		sizeof(BlockTypedef) * BlockTotalCount; // 所有块总数量结构大小
	return PoolSYS_Size;
}

/**
  * @brief  读取内存池块总大小
  * @param  pMemPool	内存池控制器地址
  * @retval 内存池块总大小
  */
static MP_uintx_t MP_readPoolBlockSize(MemPoolTypedef* pMemPool)
{
	MP_uintx_t BlockTotalSize = 0;
	if (pMemPool->pAreaList != MP_NULL) {
		for (AreaListTypedef* Area = pMemPool->pAreaList->pAreaNext; Area != NULL; Area = Area->pAreaNext) {
			BlockTotalSize += Area->pArea->Total_Count * Area->pArea->Block_Size;
		}
	}
	return BlockTotalSize;
}

/**
  * @brief  内核内存占用分配
  * @param  Continuous	内核内存占用管理结构
  * @param  size		需要分配占用大小
  * @retval 分配地址
  */
void* MP_Kmalloc(KMALLOCTypedef* Continuous, MP_uintx_t size)
{
	MP_uintx_t Addr = (MP_uintx_t)MP_NULL;
	if (Continuous->pAddr != MP_NULL) {
		if (Continuous->Size - Continuous->Used_Count >= size) {
			Addr = ((MP_uintx_t)Continuous->pAddr + Continuous->Used_Count);
			Continuous->Used_Count += size;
			return (void*)Addr;
		}
	}
	return MP_NULL;
}

/**
  * @brief  初始化块栈
  * @param  pMemPool 内存池控制器
  * @retval 内存池状态
  */
static MP_STATE MP_initBlockStack(MemPoolTypedef* pMemPool)
{
	if (pMemPool == MP_NULL)return MP_ERR;
	if (pMemPool->pAreaList == MP_NULL)return MP_ERR;
	MP_uintx_t BlockTotalCount = 0;
	KMALLOCTypedef kmalloc;
#if (__MEMPOOL_MODE == 3)
	/*内核占用从池顶部地址开始，占用池内存大小*/
	kmalloc.pAddr = (MP_uintx_t*)pMemPool->Addr_Base;
	for (AreaListTypedef* Area = MemPool->pAreaList->pAreaNext; Area != NULL; Area = Area->pAreaNext) {
		BlockTotalCount += Area->pArea->Total_Count;
	}
	kmalloc.Size = (pMemPool->Pool_Size - pMemPool->Used_Size) + (sizeof(BlockTypedef) * BlockTotalCount);
#endif
	kmalloc.Used_Count = 0;
	AreaListTypedef* pAreaList = pMemPool->pAreaList;
	BlockStackTypedef* pBlockStack = MP_NULL;
	BlockTypedef* pBlock = MP_NULL;
#if (__MEMPOOL_MODE == 3)
	for (pAreaList = pAreaList->pAreaNext; pAreaList != MP_NULL; pAreaList = pAreaList->pAreaNext) {
		pAreaList->pArea->pBlockStack = (BlockStackTypedef*)malloc(sizeof(BlockStackTypedef));
		if (pAreaList->pArea->pBlockStack == MP_NULL)return MP_ERR;
		pBlockStack = pAreaList->pArea->pBlockStack;
		pBlockStack->pTop = MP_NULL;
		pBlockStack->pBottom = MP_NULL;
		for (MP_uintx_t i = 0; i < pAreaList->pArea->Total_Count; i++) {
			/*初始化块*/
			pBlock = (BlockTypedef*)MP_Kmalloc(&kmalloc, (pAreaList->pArea->Block_Size + sizeof(BlockTypedef))); // 获取块的地址占用
			/*给第一个块记录区域地址*/
			if (pAreaList->pArea->Addr_Base == (MP_uintx_t)MP_NULL) {
				pAreaList->pArea->Addr_Base = (MP_uintx_t)pBlock;
			}
			if (pBlock == MP_NULL)return MP_ERR;
			/*压入块栈*/
			pBlock->pBlockNext = pBlockStack->pTop;
			pBlockStack->pTop = pBlock;
		}
	}
#endif
	return MP_OK;
}

/**
  * @brief  从内存池分配内存
  * @param  size 需要分配的大小
  * @retval 分配地址
  */
void* MP_malloc(MP_uintx_t size)
{
	/*获取区域头节点地址*/
	if (MemPool == MP_NULL)return MP_NULL;
	if (MemPool->pAreaList == MP_NULL)return MP_NULL;
	AreaListTypedef* pAreaList = MemPool->pAreaList;
	void* Addr = MP_NULL;
	if (size <= 0)return MP_NULL;
	size = size + (4 - (size % 4));
	for (pAreaList = pAreaList->pAreaNext; pAreaList != MP_NULL; pAreaList = pAreaList->pAreaNext) {
		if (pAreaList->pArea->Total_Count == pAreaList->pArea->Used_Count)continue;
		if (pAreaList->pArea->Block_Size >= size) {
			Addr = MP_popBlockStack(pAreaList->pArea->pBlockStack, 0xFFFFFFFF);
			if (Addr == MP_NULL)return MP_NULL;
			pAreaList->pArea->Used_Count++;
			MemPool->Used_Size += pAreaList->pArea->Block_Size;
			MP.Used_Size = MemPool->Used_Size;
			return Addr;
		}
	}
	return MP_NULL;
}

/**
  * @brief  释放内存池中内存
  * @param  Addr 要释放的内存地址
  * @retval 内存池状态
  */
MP_STATE MP_free(void* Addr)
{
	MP_uintx_t tempAddr = (MP_uintx_t)Addr;
	if (MemPool == MP_NULL)return MP_ERR;
	if (MemPool->pAreaList == MP_NULL)return MP_ERR;
	AreaListTypedef* pAreaList = MemPool->pAreaList;
	for (pAreaList = pAreaList->pAreaNext; pAreaList != MP_NULL; pAreaList = pAreaList->pAreaNext) {
		if (pAreaList->pArea->Addr_Base <= tempAddr && tempAddr <= (pAreaList->pArea->Addr_Base + (pAreaList->pArea->Block_Size+sizeof(BlockTypedef)) * pAreaList->pArea->Total_Count)) {
			if (MP_pushBlockStack(pAreaList->pArea->pBlockStack, tempAddr, 0xFFFFFFFF) == MP_OK) {
				pAreaList->pArea->Used_Count--;
				MemPool->Used_Size -= pAreaList->pArea->Block_Size;
				MP.Used_Size = MemPool->Used_Size;
				return MP_OK;
			}
			else {
				return MP_ERR;
			}
		}
	}
	return MP_ERR;
}

/**
  * @brief	压入栈
  * @param	pBlockStack	块栈地址
  * @param	Addr		压入栈时块占用的基地址
  * @param  key			密钥(块栈中密钥值=0xFFFFFFFF)
  * @retval	0为空，1否则
  */
static MP_STATE MP_pushBlockStack(BlockStackTypedef* pBlockStack, MP_uintx_t Addr, MP_uintx_t key)
{
	// 获取块占用的基地址和块地址
	BlockTypedef* pBlock = (BlockTypedef*)(Addr - sizeof(BlockTypedef));
	// 判断块是否被压栈
	if ((MP_uintx_t)(pBlock->pBlockNext) != key) {
		return MP_ERR;
	}
	pBlock->pBlockNext = pBlockStack->pTop;
	pBlockStack->pTop = pBlock;
	return MP_OK;
}

/**
  * @brief	判断块栈是否为空
  * @param	pBlockStack	块栈地址
  * @retval	0为空，1否则
  */
static char MP_emptyBlockStack(BlockStackTypedef* pBlockStack)
{
	if (pBlockStack->pTop == pBlockStack->pBottom)return 1;
	else return 0;
}

/**
  * @brief	弹出栈
  * @param	pBlockStack	块栈地址
  * @param  lock		锁值(出栈标识值=0xFFFFFFFF)
  * @retval	弹出的地址
  */
static void* MP_popBlockStack(BlockStackTypedef* pBlockStack,MP_uintx_t lock)
{
	// 判断栈是否为空
	if (MP_emptyBlockStack(pBlockStack)) {
		return MP_NULL;
	}
	BlockTypedef* pBlock = pBlockStack->pTop; // p指向栈顶节点
	pBlockStack->pTop= pBlockStack->pTop->pBlockNext; // 栈指向下一位
	pBlock->pBlockNext = (BlockTypedef*)lock; // 出栈标识
	return (void*)((MP_uintx_t)pBlock + (MP_uintx_t)sizeof(BlockTypedef));
}

/**
  * @brief  创建区域链表
  * @param  无
  * @retval 链头节点地址
  */
static AreaListTypedef* MP_createAreaList(void)
{
#if (__MEMPOOL_MODE == 3)
	AreaListTypedef* pHead;
	pHead = (AreaListTypedef*)malloc(sizeof(AreaListTypedef));
	if (pHead == MP_NULL)return MP_NULL;
	pHead->pAreaNext = MP_NULL;
	pHead->pArea = MP_NULL;
#endif
	return pHead;
}

/**
  * @brief  读取区域数量
  * @param  *pNode 头节点地址
  * @retval 区域数量
  */
static MP_uintx_t MP_readAreaCount(AreaListTypedef* pNode)
{
	MP_uintx_t len = 0;
	if (pNode == MP_NULL)return 0;
	pNode = pNode->pAreaNext;
	while (pNode != NULL){
		len++;
		pNode = pNode->pAreaNext;
	}
	return len;
}

/**
  * @brief  在区域链表中添加一个新区域节点
  * @param  *pNode		链表头节点地址
  * @param  BlockSize	块大小
  * @param	TotalCount	块总数量
  * @retval MP_STATE	内存池状态
  */
static MP_STATE MP_pushAreaList(AreaListTypedef* pNode, MP_uintx_t BlockSize, MP_uintx_t TotalCount)
{
#if (__MEMPOOL_MODE == 3)
	AreaListTypedef* pNew;
	pNew = (AreaListTypedef*)malloc(sizeof(AreaListTypedef));
	if (pNew == MP_NULL)return MP_ERR;
	pNew->pAreaNext = pNode->pAreaNext;
	pNode->pAreaNext = pNew;
	/*赋值*/
	pNew->pArea = (AreaTypedef*)malloc(sizeof(AreaTypedef));
	if (pNew->pArea == MP_NULL)return MP_ERR;
	pNew->pArea->Block_Size = BlockSize;
	pNew->pArea->Total_Count = TotalCount;
	pNew->pArea->Addr_Base = 0;
	pNew->pArea->pBlockStack = MP_NULL;
	pNew->pArea->Used_Count = 0;
#endif
	return MP_OK;
}

/**
  * @brief  区域排序 (冒泡排序，按BlockSize升序)
  * @param  *pHead 区域链表头节点地址
  * @retval 无
  */
static void MP_sortAreaList(AreaListTypedef* pNode)
{
	MP_uintx_t i, j;
	MP_uintx_t len = 0;
	AreaListTypedef* p = MP_NULL, * q = MP_NULL;
	AreaTypedef temp;
	p = pNode->pAreaNext;
	while (p != NULL) {
		len++;
		p = p->pAreaNext;
	}
	p = pNode->pAreaNext;
	if (p != NULL) {
		for (i = 0, p = pNode->pAreaNext; i < len - 1; i++, p = p->pAreaNext) {
			if (p != NULL) {
				for (j = i + 1, q = p->pAreaNext; j < len; j++, q = q->pAreaNext) {
					if (p->pArea->Block_Size > q->pArea->Block_Size) {
						temp = *p->pArea;
						*p->pArea = *q->pArea;
						*q->pArea = temp;
					}
				}
			}
		}
	}
}

/**
  * @brief  读取区域数量
  * @param  无
  * @retval 区域数量
  */
unsigned int MP_readAreaNumber(void)
{
	unsigned int len = 0;
	AreaListTypedef* pAreaList = MP_NULL;
	pAreaList = MemPool->pAreaList;
	while (pAreaList->pAreaNext!=MP_NULL) {
		pAreaList = pAreaList->pAreaNext;
		len++;
	}
	return len;
}

/**
  * @brief  读取指定区域信息(从栈顶地址开始地址起始为0)
  * @param  num 区域号
  * @retval 区域信息
  */
AreaTypedef MP_readAreaMsg(unsigned int num)
{
	unsigned int len = 0;
	AreaListTypedef* pAreaList = MP_NULL;
	AreaTypedef Area;
	Area.Addr_Base = (MP_uintx_t)MP_NULL;
	Area.pBlockStack = MP_NULL;
	Area.Block_Size = 0;
	Area.Total_Count = 0;
	Area.Used_Count = 0;
	pAreaList = MemPool->pAreaList;
	while (pAreaList->pAreaNext != MP_NULL) {
		pAreaList = pAreaList->pAreaNext;
		len++;
		if (len == num) {
#if __AREA_SHOW_ADDR
			Area.Addr_Base = pAreaList->pArea->Addr_Base;
			Area.pBlockStack = pAreaList->pArea->pBlockStack;
#endif
			Area.Block_Size = pAreaList->pArea->Block_Size;
			Area.Total_Count = pAreaList->pArea->Total_Count;
			Area.Used_Count = pAreaList->pArea->Used_Count;
			break;
		}
	}
	return Area;
}

/**
  * @brief  读取块数量
  * @param  无
  * @retval 块数量
  */
unsigned int MP_readBlockNumber(void)
{
	unsigned int len = 0;
	AreaListTypedef* pAreaList = MP_NULL;
	pAreaList = MemPool->pAreaList;
	while (pAreaList->pAreaNext != MP_NULL) {
		pAreaList = pAreaList->pAreaNext;
		len += pAreaList->pArea->Total_Count;
	}
	return len;
}

/**
  * @brief MP初始化
  * @param 无
  * @retval MP_STATE 初始化状态
  */
MP_STATE MP_init(void)
{
	MP_STATE return_state= MP_setMemPool(0, 0); // 设置内存池，因为使用的是模式3，地址和大小均会被忽略，这里写任意值
	if (return_state == MP_ERR) return return_state;
	for (MP_uintx_t i = 0; (8 * i + 8) <= 512; i++) {
		return_state=MP_addArea((8 + 8 * i), (4096 / (8 + 8 * i))); // 添加区域，每个区域包含(4096/(8+8*i))个(8+8*i)字节块
	}

	if (return_state == MP_ERR) return return_state;
	return_state=MP_initMemPool(); // 初始化内存池
	return return_state;

}
