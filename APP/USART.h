#ifndef __USART_H
#define __USART_H

#include <stdint.h>
#include "lwrb/lwrb.h"

extern lwrb_t Usart1RxRingBuffer; //串口1接收环形缓冲区
extern lwrb_t Usart1TxRingBuffer; //串口1发送环形缓冲区

void UsartConfig(void);
// void UsartDmaSend(uint8_t* data, uint8_t dataSize);  //串口1 DMA发送
void JustFloatShow(int Num, ...);   //Justfloat 数据协议
void UsartFlushBuffer(void);    //串口发送环形缓冲区数据

#endif  // __USART_H

