#ifndef __AS5047P_H
#define __AS5047P_H

#include <stdint.h>

void AS5047PInit(void); // AS5047P初始化
int8_t AS5047PReadCount(uint16_t* const data); // AS5047P读取计数值

#endif //  __AS5047P_H



