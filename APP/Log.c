#include "Log.h"
#include <cmsis_compiler.h>
#include <stdint.h>
#include <string.h>
#include <stdatomic.h>
#include "Flash.h"

#if __LOG_PRINTF_ENABLE == 1
volatile uint8_t _Log_Printf_EnableFlag_ = 1;  // 允许日志打印
#endif

#if __LOG_LEVEL > 0

#define __I volatile const
#define __IO volatile

#define Log_Flash_Unlock( ) FMCUnlock( )
#define Log_Flash_Lock( ) FMCLock( )
#define Log_Flash_ErasePage(addr) FMCErasePage(addr)
#define Log_Flash_WriteHalfWord(addr, log) FMCWriteHalfWord(addr, log)
#define Log_Flash_ClearFlag( ) FMCClearFlag( )

/// @brief 日志数据页起始地址
#define LOG_FLASH_START_ADDR ((uint32_t)(0x0803A000))
/// @brief 日志数据页大小(单位：字节)
#define LOG_FLASH_PAGE_SIZE  ((uint16_t)FLASH_BANK0_PAGE_SIZE)
/// @brief 日志数据页数量
#define LOG_FLASH_PAGE_NUM   ((uint8_t)(2))
/// @brief 日志数据页结束地址
#define LOG_FLASH_END_ADDR   ((uint32_t)(LOG_FLASH_START_ADDR + LOG_FLASH_PAGE_NUM *  LOG_FLASH_PAGE_SIZE - 1))
/// @brief 日志缓冲区大小(单位：字节)
#define LOG_BUFFER_SIZE ((uint8_t)(0x20))

static struct _LogInfo
{
    uint8_t pageIndex;  // 数据页偏移
    uint16_t pageOffset;    // 缓冲区在页内的偏移
    atomic_uchar bufferIndex;    // 当前使用的缓冲区索引
    atomic_uchar bufferOffset;  // 缓冲区内日志长度
    LogIndex buffer[2][LOG_BUFFER_SIZE];    // 日志缓冲区
} logInfo = { 0 };

/// @brief 静态断言,确保日志参数合法
_Static_assert(LOG_FLASH_START_ADDR < LOG_FLASH_END_ADDR, "LOG_FLASH_START_ADDR must be less than LOG_FLASH_END_ADDR");
_Static_assert(LOG_FLASH_PAGE_SIZE > 0 && LOG_FLASH_PAGE_SIZE < UINT16_MAX, "LOG_FLASH_PAGE_SIZE must be between 1 and 65536");
_Static_assert(LOG_FLASH_PAGE_NUM > 0 && LOG_FLASH_PAGE_NUM < UINT8_MAX, "LOG_DATA_PAGE_NUM must be less than 256");
_Static_assert(LOG_FLASH_END_ADDR > LOG_FLASH_START_ADDR, "LOG_FLASH_END_ADDR must be greater than LOG_FLASH_START_ADDR");
_Static_assert(LOG_BUFFER_SIZE > 0 && LOG_BUFFER_SIZE < UINT8_MAX, "LOG_BUFFER_SIZE must be less than 256");
_Static_assert(sizeof(logInfo.buffer[0]) == LOG_BUFFER_SIZE, "Log Buffer size error");
_Static_assert(sizeof(logInfo.buffer[0]) <= LOG_FLASH_PAGE_SIZE, "Log Buffer size is too large");
_Static_assert(sizeof(logInfo.buffer[0]) % 2 == 0, "Log Buffer size must be even");

/// @brief 日志模块初始化
void Log_Init(void)
{
    logInfo.pageIndex = 0;
    logInfo.pageOffset = 0;
    logInfo.bufferIndex = 0;
    atomic_store_explicit(&logInfo.bufferOffset, 0, memory_order_relaxed);
    memset(logInfo.buffer, _LogIndex_None, sizeof(logInfo.buffer));
    for(uint8_t i = 0; i < LOG_FLASH_PAGE_NUM; i++)
    {
        // 计算当前页开始地址
        const uintptr_t addr = LOG_FLASH_START_ADDR + i * LOG_FLASH_PAGE_SIZE;
        // 读取当前页最后一个字节数据
        uint16_t data = *((__I uint16_t*)(addr + LOG_FLASH_PAGE_SIZE - 2));
        if(data == 0xFFFF)
        {/// 当前页未满,找到日志写入位置
            for(uint16_t j = 0; j < LOG_FLASH_PAGE_SIZE; j += 2)
            {
                // 读取当前页偏移数据
                data = *((__I uint16_t*)(addr + j));
                if(data == 0xFFFF)
                {// 找到第一个无效日志索引位置
                    logInfo.pageIndex = i;
                    logInfo.pageOffset = j;
                    return;
                }
            }
        }
    }
}

/// @brief 日志数据更新到Flash
/// @param isForceWrite 强制写入标志,为1时强制写入,为0时按正常条件写入
void Log_Update(void)
{
    const uint8_t bufferIndex = atomic_fetch_xor_explicit(&logInfo.bufferIndex, 0x01, memory_order_acq_rel);
    const uint8_t offset = atomic_exchange_explicit(&logInfo.bufferOffset, 0, memory_order_acq_rel);
    uint8_t* const buffer = logInfo.buffer[bufferIndex];

    Log_Flash_Unlock( );
    Log_Flash_ClearFlag( );
    for(uint8_t i = 0; i < offset;)
    {
        if(logInfo.pageOffset < LOG_FLASH_PAGE_SIZE)
        {
            uintptr_t addr = LOG_FLASH_START_ADDR + logInfo.pageIndex * LOG_FLASH_PAGE_SIZE + logInfo.pageOffset;
            uint16_t log = buffer[i + 1] << 8 | buffer[i];
            if(Log_Flash_WriteHalfWord(addr, log)) { i += 2; }
            else { Log_Flash_WriteHalfWord(addr, 0x0000); } // 写入失败,填充0x0000,并跳过
            logInfo.pageOffset += 2;
        }
        else
        {
            uint8_t pageIndex = (logInfo.pageIndex + 1) % LOG_FLASH_PAGE_NUM;
            uintptr_t addr = LOG_FLASH_START_ADDR + pageIndex * LOG_FLASH_PAGE_SIZE;
            if(Log_Flash_ErasePage(addr))
            {/// 擦除下一页成功,更新日志信息
                logInfo.pageIndex = pageIndex;
                logInfo.pageOffset = 0;
            }
            else
            {/// 擦除失败,停止写入
                break;
            }
        }
    }
    Log_Flash_ClearFlag( );
    Log_Flash_Lock( );
    memset(buffer, _LogIndex_None, LOG_BUFFER_SIZE);    // 清空缓冲区
}

/// @brief 日志记录函数
/// @param log 日志索引
/// @note 不应该直接调用下列函数,而应该使用对应宏定义Log_Error/Log_Warn/Log_Info/Log_Debug
void _Log_Write(const LogIndex log)
{
    uint16_t offset = atomic_fetch_add_explicit(&logInfo.bufferOffset, 1, memory_order_acq_rel);
    uint8_t index = (offset >> 8) & 0x01;
    offset &= 0xFF;
    if(offset >= LOG_BUFFER_SIZE) return;   // 日志缓冲区已满
    logInfo.buffer[index][offset] = log;
}

/// @brief 读取日志数据
/// @param buffer 输出日志数据缓冲区
/// @param length 读取日志数据长度(单位：字节)
void Log_Read(uint8_t* buffer, uint8_t length)
{
    const uint8_t bufferIndex = (logInfo.bufferOffset >> 8) & 0x01;
    const uint8_t offset = logInfo.bufferOffset & 0xFF;
    if(buffer != NULL && length > 0)
    {
        uintptr_t addr = (LOG_FLASH_START_ADDR + logInfo.pageIndex * LOG_FLASH_PAGE_SIZE + logInfo.pageOffset - 1);
        for(uint8_t i = 1; i <= length; i++)
        {
            if(i <= offset)
            {
                buffer[length - i] = logInfo.buffer[bufferIndex][offset - i];
            }
            else
            {
                if(addr >= LOG_FLASH_START_ADDR)
                    buffer[length - i] = *((__I uint8_t*)(addr--));
                else
                    addr = LOG_FLASH_END_ADDR;
            }
        }
    }
}

#endif  // __LOG_LEVEL > 0
