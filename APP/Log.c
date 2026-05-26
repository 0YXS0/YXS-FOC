#include "Log.h"
#include <stdint.h>
#include <string.h>
#include <stdatomic.h>
#include "Flash.h"

#if __LOG_LEVEL > 0

#if __LOG_ATOMIC_ENABLE == 1
#define ATOMIC_LOAD(var) atomic_load_explicit(&(var), __ATOMIC_SEQ_CST)
#define ATOMIC_STORE(var, val) atomic_store_explicit(&(var), (val), __ATOMIC_SEQ_CST)
#define ATOMIC_COMPARE_WEAK(var, expected, desired) atomic_compare_exchange_weak_explicit(&(var), (expected), (desired), __ATOMIC_SEQ_CST, __ATOMIC_SEQ_CST)
#else
#define ATOMIC_LOAD(var) (var)
#define ATOMIC_STORE(var, val) do { (var) = (val); } while(0)
#define ATOMIC_COMPARE_WEAK(var, expected, desired) ((var) == *(expected) ? ((var) = (desired), 1) : (*(expected) = (var), 0))
#endif

/// @brief 日志数据页起始地址
#define LOG_FLASH_START_ADDR ((uintptr_t)(0x0803A000))
/// @brief 日志数据页大小(单位：字节)
#define LOG_FLASH_PAGE_SIZE  ((uint16_t)FLASH_BANK0_PAGE_SIZE)
/// @brief 日志数据页数量
#define LOG_FLASH_PAGE_NUM   ((uint8_t)(2))
/// @brief 日志数据页结束地址
#define LOG_FLASH_END_ADDR   ((uintptr_t)(LOG_FLASH_START_ADDR + LOG_FLASH_PAGE_NUM *  LOG_FLASH_PAGE_SIZE - 1))
/// @brief 日志缓冲区大小（槽位数，每槽位 2 字节）
#define LOG_BUFFER_SIZE ((uint8_t)(1 << 5))
#define LOG_BUFFER_MASK (LOG_BUFFER_SIZE - 1)

typedef union _Log_t
{
    uint16_t us;
    struct member
    {
        LogIndex_t logIndex : 8;
        uint8_t res : 3;    // 保留位，当前未使用，默认值为全1
        uint8_t level : 2;
        LogParamType_t paramType : 3;
    } m;
} Log_t;
_Static_assert(sizeof(Log_t) == sizeof(uint16_t), "Log_t size mismatch");

struct _LogBuffer_t
{
    uint8_t pageIndex;          // 当前写入的页索引
    uint16_t pageOffset;        // 当前写入页的位置（字节偏移）
    atomic_uchar startIndex; // 环形缓冲区起始索引
    atomic_uchar endIndex;   // 环形缓冲区结束索引
    Log_t buffer[LOG_BUFFER_SIZE];
};
static struct _LogBuffer_t _logBuffer = { 0 };

_Static_assert(LOG_BUFFER_SIZE <= 128, "Log buffer size must be <= 128 for unambiguous index arithmetic");
_Static_assert(LOG_BUFFER_SIZE >= 3, "Log buffer size must be >= 3 for multi-slot parameter writes");
_Static_assert(sizeof(_logBuffer.buffer) == (LOG_BUFFER_SIZE * sizeof(Log_t)), "Log buffer size mismatch");
_Static_assert((LOG_BUFFER_SIZE& (LOG_BUFFER_SIZE - 1)) == 0, "Log buffer size must be power of 2");
_Static_assert(LOG_FLASH_PAGE_SIZE < UINT16_MAX, "Log flash page size too large");
_Static_assert(LOG_FLASH_PAGE_NUM > 0, "Log flash page num must be greater than 0");
_Static_assert(LOG_FLASH_PAGE_NUM < UINT8_MAX, "Log flash page num too large");
_Static_assert(LOG_FLASH_START_ADDR < LOG_FLASH_END_ADDR, "Log flash address range invalid");

static uint8_t getBufferUsedSize(void)
{
    uint8_t start = ATOMIC_LOAD(_logBuffer.startIndex);
    uint8_t end = ATOMIC_LOAD(_logBuffer.endIndex);
    return (uint8_t)(end - start);
}

/// @brief 写入日志（内部函数）
/// @note 不应直接调用此函数，请使用 Log_Debug/Log_Info/Log_Warn/Log_Error 及对应的 WithParam 宏
/// @param logIndex 日志索引
/// @param level 日志等级
/// @param paramAddr 参数地址
/// @param paramType 参数类型
void _Log_Write(LogIndex_t logIndex, LogLevel_t level, const void* paramAddr, LogParamType_t paramType)
{
    Log_t log = { .m.level = level, .m.res = 0x7, .m.logIndex = logIndex, .m.paramType = paramType };
    uint8_t index, startIndex;

    switch(paramType)
    {
    case LogParamType_None:
#if __LOG_ATOMIC_ENABLE == 1
    {
        uint8_t newIndex;
        do
        {
            index = ATOMIC_LOAD(_logBuffer.endIndex);
            startIndex = ATOMIC_LOAD(_logBuffer.startIndex);
            if((uint8_t)(index - startIndex) >= LOG_BUFFER_SIZE) return;
            newIndex = index + 1;
        } while(ATOMIC_COMPARE_WEAK(_logBuffer.endIndex, &index, newIndex));
    }
#else
        index = _logBuffer.endIndex;
        startIndex = _logBuffer.startIndex;
        if((uint8_t)(index - startIndex) >= LOG_BUFFER_SIZE) return;
        _logBuffer.endIndex = index + 1;
#endif
        _logBuffer.buffer[index & LOG_BUFFER_MASK] = log;
        break;

    case LogParamType_Uint8:
    case LogParamType_Int8:
        if(paramAddr == NULL) break;
#if __LOG_ATOMIC_ENABLE == 1
    {
        uint8_t newIndex;
        do
        {
            index = ATOMIC_LOAD(_logBuffer.endIndex);
            startIndex = ATOMIC_LOAD(_logBuffer.startIndex);
            if((uint8_t)(index - startIndex) > LOG_BUFFER_SIZE - 2) return;
            newIndex = index + 2;
        } while(ATOMIC_COMPARE_WEAK(_logBuffer.endIndex, &index, newIndex));
    }
#else
        index = _logBuffer.endIndex;
        startIndex = _logBuffer.startIndex;
        if((uint8_t)(index - startIndex) > LOG_BUFFER_SIZE - 2) return;
        _logBuffer.endIndex = index + 2;
#endif
        _logBuffer.buffer[index & LOG_BUFFER_MASK] = log;
        _logBuffer.buffer[(index + 1) & LOG_BUFFER_MASK].us = *(uint8_t*)paramAddr;
        break;

    case LogParamType_Uint16:
    case LogParamType_Int16:
        if(paramAddr == NULL) break;
#if __LOG_ATOMIC_ENABLE == 1
    {
        uint8_t newIndex;
        do
        {
            index = ATOMIC_LOAD(_logBuffer.endIndex);
            startIndex = ATOMIC_LOAD(_logBuffer.startIndex);
            if((uint8_t)(index - startIndex) > LOG_BUFFER_SIZE - 2) return;
            newIndex = index + 2;
        } while(ATOMIC_COMPARE_WEAK(_logBuffer.endIndex, &index, newIndex));
    }
#else
        index = _logBuffer.endIndex;
        startIndex = _logBuffer.startIndex;
        if((uint8_t)(index - startIndex) > LOG_BUFFER_SIZE - 2) return;
        _logBuffer.endIndex = index + 2;
#endif
        _logBuffer.buffer[index & LOG_BUFFER_MASK] = log;
        _logBuffer.buffer[(index + 1) & LOG_BUFFER_MASK].us = *(uint16_t*)paramAddr;
        break;

    case LogParamType_Uint32:
    case LogParamType_Int32:
    case LogParamType_Float:
        if(paramAddr == NULL) break;
#if __LOG_ATOMIC_ENABLE == 1
    {
        uint8_t newIndex;
        do
        {
            index = ATOMIC_LOAD(_logBuffer.endIndex);
            startIndex = ATOMIC_LOAD(_logBuffer.startIndex);
            if((uint8_t)(index - startIndex) > LOG_BUFFER_SIZE - 3) return;
            newIndex = index + 3;
        } while(ATOMIC_COMPARE_WEAK(_logBuffer.endIndex, &index, newIndex));
    }
#else
        index = _logBuffer.endIndex;
        startIndex = _logBuffer.startIndex;
        if((uint8_t)(index - startIndex) > LOG_BUFFER_SIZE - 3) return;
        _logBuffer.endIndex = index + 3;
#endif
        _logBuffer.buffer[index & LOG_BUFFER_MASK] = log;
        memcpy(&_logBuffer.buffer[(index + 1) & LOG_BUFFER_MASK], paramAddr, 4);
        break;

    default:
        break;
    }
}

/// @brief 初始化日志模块
void Log_Init(void)
{
    _logBuffer.pageIndex = 0;
    _logBuffer.pageOffset = 0;
    ATOMIC_STORE(_logBuffer.startIndex, 0);
    ATOMIC_STORE(_logBuffer.endIndex, 0);
    memset(_logBuffer.buffer, _LogIndex_None, sizeof(_logBuffer.buffer));

    uint8_t found = 0;
    for(uint8_t i = 0; i < LOG_FLASH_PAGE_NUM; i++)
    {
        // 检查页尾（最后两个字节）是否为 0xFFFF，若不是则表示页已写满
        uint16_t tail = *(volatile const uint16_t*)(LOG_FLASH_START_ADDR + (i + 1) * LOG_FLASH_PAGE_SIZE - 2);
        if(tail != 0xFFFF)
            continue;   // 本页已满，检查下一页

        // 页尾为空，在本页中查找第一个空闲位置
        for(uint16_t j = 0; j < LOG_FLASH_PAGE_SIZE; j += 2)
        {
            uint16_t data = *(volatile const uint16_t*)(LOG_FLASH_START_ADDR + i * LOG_FLASH_PAGE_SIZE + j);
            if(data == 0xFFFF)
            {
                _logBuffer.pageIndex = i;
                _logBuffer.pageOffset = j;
                found = 1;
                break;
            }
        }
        if(found)
            break;
    }

    // 若所有页都已写满，则回绕到第一页，擦除并从头开始
    if(!found)
    {
        _logBuffer.pageIndex = 0;
        _logBuffer.pageOffset = 0;
        FMCUnlock( );
        FMCClearFlag( );
        FMCErasePage(LOG_FLASH_START_ADDR);
        FMCClearFlag( );
        FMCLock( );
    }
}

/// @brief 将缓冲区日志写入Flash
/// @param IsForcedFlush 是否强制刷新(!0：强制刷新; 0：非强制刷新)
/// @return 实际成功写入 Flash 的槽位数（0 表示无数据、未达刷新阈值或写入失败）
/// @note 非强制刷新时，只有当缓冲区日志超过2/3时才会写入Flash
/// @attention 仅限主循环调用，不可在中断上下文中使用（Flash 操作非重入，且与 Log_Read 共享 pageIndex/pageOffset）
uint8_t Log_Flush(uint8_t IsForcedFlush)
{
    uint8_t needWriteLen = getBufferUsedSize( );
    uint8_t flushedCount = 0;
    /// @note 刷新条件：非强制刷新时，只有当缓冲区日志超过2/3时才会写入Flash；强制刷新时，只要有日志就写入Flash
    if((!IsForcedFlush && needWriteLen < (LOG_BUFFER_SIZE * 2 / 3)) || needWriteLen == 0)
        return 0;

    FMCUnlock( );
    FMCClearFlag( );

    for(uint8_t i = 0; i < needWriteLen; )
    {
        if(_logBuffer.pageOffset < LOG_FLASH_PAGE_SIZE)
        {
            uint8_t index = ATOMIC_LOAD(_logBuffer.startIndex);
            if(index == ATOMIC_LOAD(_logBuffer.endIndex)) break;  // 缓冲区已空，无需继续
            Log_t log = _logBuffer.buffer[index & LOG_BUFFER_MASK];
            uintptr_t addr = LOG_FLASH_START_ADDR + _logBuffer.pageIndex * LOG_FLASH_PAGE_SIZE + _logBuffer.pageOffset;

            if(FMCWriteHalfWord(addr, log.us))
            {
                _logBuffer.pageOffset += sizeof(Log_t);
                ATOMIC_STORE(_logBuffer.startIndex, index + 1);
                i += 1;
                flushedCount++;
            }
            else
            {
                // 写入失败，跳过当前地址，避免死循环重试坏块
                FMCWriteHalfWord(addr, 0x0000); // 标记为无效日志
                _logBuffer.pageOffset += sizeof(Log_t);
                break;
            }
        }
        else
        {
            // 当前页写满，擦除下一页（环形）
            uint8_t nextPage = (_logBuffer.pageIndex + 1) % LOG_FLASH_PAGE_NUM;
            uintptr_t eraseAddr = LOG_FLASH_START_ADDR + nextPage * LOG_FLASH_PAGE_SIZE;

            if(FMCErasePage(eraseAddr))
            {
                _logBuffer.pageOffset = 0;
                _logBuffer.pageIndex = nextPage;
            }
            else
            {
                break;
            }
        }
    }

    FMCClearFlag( );
    FMCLock( );
    return flushedCount;
}

/// @brief 从 Flash 读取最近 maxLen 个槽位（最新数据在 buffer 低地址）
/// @param buffer 输出缓冲区（uint16_t 数组，每个元素存储一个 2 字节槽位）
/// @param maxLen 最多读取的槽位数
/// @return 实际读取的槽位数
/// @note 读取时只会从 Flash 中获取日志数据，不会读、改缓冲区状态
/// @attention 仅限主循环调用，不可在中断上下文中使用（与 Log_Flush 共享 pageIndex/pageOffset）
uint8_t Log_Read(uint16_t* buffer, uint8_t maxLen)
{
    if(buffer == NULL || maxLen == 0)
        return 0;

    uint16_t* flashPtr = (uint16_t*)(LOG_FLASH_START_ADDR + _logBuffer.pageIndex * LOG_FLASH_PAGE_SIZE + _logBuffer.pageOffset) - 1;
    uint8_t count = 0;

    for(uint8_t i = 0; i < maxLen; i++)
    {
        // 从 Flash 读取更旧的日志
        if(flashPtr < (uint16_t*)LOG_FLASH_START_ADDR)
        {
            // 越界，跳到最后一页末尾
            flashPtr = (uint16_t*)(LOG_FLASH_END_ADDR - 1);
        }
        uint16_t data = *flashPtr;
        if(data == 0xFFFF) break;  // 读到空数据，后续都是空白
        buffer[i] = data;
        flashPtr--;
        count++;
    }
    return count;
}

#endif  // __LOG_LEVEL > 0
