#ifndef __SPI_H
#define __SPI_H

#include <stdint.h>

void SPI_Config(void); // 初始化SPI
int8_t SPI_Read(uint16_t* const data); // SPI读取数据(使用前需要先拉低片选信号)
int8_t SPI_Write(const uint16_t data); // SPI写入数据(使用前需要先拉低片选信号)

#endif // __SPI_H




