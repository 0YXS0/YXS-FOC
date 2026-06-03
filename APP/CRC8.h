#ifndef __CRC8_H
#define __CRC8_H

#include <stdint.h>

/// @brief 计算 CRC-8 (poly 0x07, init 0x00)
/// @param data 数据指针
/// @param len 数据长度
/// @return CRC-8 值
uint8_t CRC8_Calculate(const uint8_t* data, uint32_t len);

/// @brief 增量计算单字节 CRC-8
static inline uint8_t CRC8_CalculateByte(uint8_t crc, uint8_t data)
{
    extern const uint8_t crc8_table[256];
    return crc8_table[crc ^ data];
}
/// @brief 增量计算多字节 CRC-8 (等价于逐字节调用 CalculateByte)
uint8_t CRC8_CalculateContinue(uint8_t crc, const uint8_t* data, uint32_t len);

#endif /* __CRC8_H */
