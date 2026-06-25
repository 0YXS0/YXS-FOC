#ifndef __CAN_H
#define __CAN_H

#include "gd32f30x_can.h"
#include "lwrb/lwrb.h"

/* 接收环形缓冲区（ISR 写入，协议层读取） */
extern lwrb_t CANRxRingBuffer;

/*------------------硬件驱动 API------------------*/
void  CanConfig(void);
int8_t CanSend(uint32_t can_periph, can_trasnmit_message_struct* m);

#endif // __CAN_H
