#ifndef __CAN_H
#define __CAN_H

#include "gd32f30x_can.h"

void CanConfig(uint8_t nodeID);   // 初始化CAN0
int8_t CanSend(uint32_t can_periph, can_trasnmit_message_struct* m);    // 设置CANOpen数据发送函数

#endif // __CAN_H

