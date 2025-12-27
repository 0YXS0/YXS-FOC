#include "Flash.h"
#include "gd32f30x_fmc.h"

inline void FMCUnlock(void)
{
    fmc_bank0_unlock( );    // 解锁bank0
}

inline void FMCLock(void)
{
    fmc_bank0_lock( );  // 锁定bank0
}

inline void FMCClearFlag(void)
{
    fmc_flag_clear(FMC_FLAG_BANK0_END);
    fmc_flag_clear(FMC_FLAG_BANK0_WPERR);
    fmc_flag_clear(FMC_FLAG_BANK0_PGERR);
}

inline bool FMCErasePage(uint32_t address)
{
    return fmc_page_erase(address) == FMC_READY;
}

inline bool FMCWriteHalfWord(uint32_t address, uint16_t data)
{
    return fmc_halfword_program(address, data) == FMC_READY;
}

inline bool FMCWriteWord(uint32_t address, uint32_t data)
{
    return fmc_word_program(address, data) == FMC_READY;
}

/// @brief 擦除Flash页
/// @param startAddr 起始页开始地址
/// @param pageNum 页数
bool FMCErasePages(const uint32_t startAddr, uint8_t pageNum)
{
    if(pageNum == 0) return true;
    fmc_bank0_unlock( );    // 解锁bank0
    fmc_flag_clear(FMC_FLAG_BANK0_END);
    fmc_flag_clear(FMC_FLAG_BANK0_WPERR);
    fmc_flag_clear(FMC_FLAG_BANK0_PGERR);
    for(uint8_t i = 0; i < pageNum; i++)
    {
        if(fmc_page_erase(startAddr + i * FLASH_BANK0_PAGE_SIZE) != FMC_READY)
        {// 擦除失败
            return false;
        }

        fmc_flag_clear(FMC_FLAG_BANK0_END);
        fmc_flag_clear(FMC_FLAG_BANK0_WPERR);
        fmc_flag_clear(FMC_FLAG_BANK0_PGERR);
    }
    fmc_bank0_lock( );  // 锁定bank0
    return true;
}

/// @brief 以1字节为单位写入Flash
/// @param startAddr 起始地址
/// @param data 数据
/// @param size 数据大小(单位:字节)
/// @return 写入成功返回True,否则返回False
bool FMCWriteBytes(uint32_t startAddr, const uint8_t* data, uint32_t size)
{
    uint32_t temp = 0, remain = size;
    if(size == 0) return true;
    if(data == 0) return false;

    fmc_bank0_unlock( );    // 解锁bank0
    for(uint32_t i = 0; remain > 0; i += 4)
    {
        temp = 0xFFFFFFFF;
        if(remain >= 4)
        {/// 剩余数据大于等于4字节
            temp = data[i] | (data[i + 1] << 8) | (data[i + 2] << 16) | (data[i + 3] << 24);
            remain -= 4;
        }
        else
        {/// 剩余数据小于4字节
            if(remain >= 1) temp = (temp & 0xFFFFFF00) | data[i];
            if(remain >= 2) temp = (temp & 0xFFFF00FF) | (data[i + 1] << 8);
            if(remain >= 3) temp = (temp & 0xFF00FFFF) | (data[i + 2] << 16);
            remain = 0;
        }

        if(fmc_word_program(startAddr + i, temp) != FMC_READY)
        {/// 写入失败
            fmc_bank0_lock( );  // 锁定bank0
            return false;
        }
    }
    fmc_bank0_lock( );  //锁定bank0
    return true;
}

/// @brief 以4字节为单位写入Flash
/// @param startAddr 起始地址
/// @param data 数据
/// @param size 数据大小(单位:4字节)
bool FMCWriteWords(uint32_t startAddr, const uint32_t* data, uint32_t size)
{
    if(!size || !data) return false;

    fmc_bank0_unlock( );    // 解锁bank0
    for(uint32_t i = 0; size > 0 && i < size; i++)
    {
        // 写入数据
        if(fmc_word_program(startAddr + i * 4, data[i]) != FMC_READY)
        {// 写入失败
            fmc_bank0_lock( );  // 锁定bank0
            return false;
        }
    }
    fmc_bank0_lock( );  // 锁定bank0
    return true;
}
