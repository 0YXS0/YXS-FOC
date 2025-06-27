#ifndef __USART_H
#define __USART_H

#include <stdint.h>

void UsartConfig(void);
void UsartDmaSend(uint8_t* data, uint8_t dataSize);  //串口1 DMA发送
void JustFloatShow(int Num, ...);   //Justfloat 数据协议

#endif  // __USART_H

