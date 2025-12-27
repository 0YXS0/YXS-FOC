#ifndef __FLASH_H
#define __FLASH_H

#include <stdint.h>
#include "define.h"

#define FLASH_BANK0_PAGE_SIZE 0x800 // bank0的页大小(2KB)

void FMCUnlock(void);
void FMCLock(void);
void FMCClearFlag(void);
bool FMCErasePage(uint32_t address);
bool FMCWriteHalfWord(uint32_t address, uint16_t data);
bool FMCWriteWord(uint32_t address, uint32_t data);
bool FMCErasePages(uint32_t startAddr, uint8_t pageNum);    //擦除Flash页
bool FMCWriteBytes(uint32_t startAddr, const uint8_t* data, uint32_t size);    //写入Flash
bool FMCWriteWords(uint32_t startAddr, const uint32_t* data, uint32_t size);    //写入Flash

#endif // !FLASH_H
