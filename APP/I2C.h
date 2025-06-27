#ifndef __I2C_H
#define __I2C_H

#include <stdint.h>

void I2C_Config(void);

int8_t I2C_Write(uint32_t I2CX, uint8_t DevAddress, uint8_t RegAddress, const uint8_t* data, uint8_t dataSize);
int8_t I2C_Read(uint32_t I2CX, uint8_t DevAddress, uint8_t RegAddress, uint8_t* const data, uint8_t dataSize);

#endif  //__I2C_H